#include "craft_vk.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CVK_CHECK(expr)                                                          \
    do {                                                                         \
        VkResult cvk_r__ = (expr);                                               \
        if (cvk_r__ != VK_SUCCESS) {                                             \
            fprintf(stderr, "[CraftVk ERROR] %s failed (%d) at %s:%d\n",         \
                    #expr, (int)cvk_r__, __FILE__, __LINE__);                    \
            return false;                                                        \
        }                                                                        \
    } while (0)

static uint8_t *cvk_read_file(const char *path, size_t *out_sz) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return NULL; }
    long sz = ftell(f);
    if (sz <= 0) { fclose(f); return NULL; }
    rewind(f);
    uint8_t *buf = (uint8_t *)malloc((size_t)sz);
    if (!buf) { fclose(f); return NULL; }
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf); fclose(f); return NULL;
    }
    fclose(f);
    *out_sz = (size_t)sz;
    return buf;
}

static bool cvk_load_shader(VkDevice dev, const char *shader_dir, const char *name, VkShaderModule *out_mod) {
    const char *prefixes[3] = { shader_dir ? shader_dir : "./shaders", "./shaders", "./build/shaders" };
    char path[512];
    uint8_t *code = NULL;
    size_t sz = 0;
    for (int i = 0; i < 3; ++i) {
        snprintf(path, sizeof(path), "%s/%s", prefixes[i], name);
        code = cvk_read_file(path, &sz);
        if (code) break;
    }
    if (!code) {
        fprintf(stderr, "[CraftVk ERROR] Shader not found: %s\n", name);
        return false;
    }
    VkShaderModuleCreateInfo smci = {0};
    smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smci.codeSize = sz;
    smci.pCode = (const uint32_t *)code;
    VkResult res = vkCreateShaderModule(dev, &smci, NULL, out_mod);
    free(code);
    if (res != VK_SUCCESS) {
        fprintf(stderr, "[CraftVk ERROR] vkCreateShaderModule(%s) failed (%d)\n", name, (int)res);
        return false;
    }
    return true;
}

static uint32_t cvk_find_mem(VkPhysicalDevice phys, uint32_t filter, VkMemoryPropertyFlags props) {
    VkPhysicalDeviceMemoryProperties mp;
    vkGetPhysicalDeviceMemoryProperties(phys, &mp);
    for (uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
        if ((filter & (1U << i)) && ((mp.memoryTypes[i].propertyFlags & props) == props)) {
            return i;
        }
    }
    return UINT32_MAX;
}

static bool cvk_create_buf(const CraftVk *c, VkDeviceSize sz, VkBufferUsageFlags usage,
                           VkMemoryPropertyFlags props, const void *data, CraftGpuBuf *out) {
    VkBufferCreateInfo bci = {0};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = sz;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    CVK_CHECK(vkCreateBuffer(c->device, &bci, NULL, &out->buffer));

    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(c->device, out->buffer, &req);
    uint32_t mt = cvk_find_mem(c->phys, req.memoryTypeBits, props);
    if (mt == UINT32_MAX) return false;

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    CVK_CHECK(vkAllocateMemory(c->device, &mai, NULL, &out->memory));
    CVK_CHECK(vkBindBufferMemory(c->device, out->buffer, out->memory, 0));
    out->size = sz;

    if (data) {
        void *mapped = NULL;
        CVK_CHECK(vkMapMemory(c->device, out->memory, 0, sz, 0, &mapped));
        memcpy(mapped, data, (size_t)sz);
        vkUnmapMemory(c->device, out->memory);
    }
    return true;
}

static bool cvk_update_buf(VkDevice dev, CraftGpuBuf *b, const void *data, VkDeviceSize bytes) {
    if (bytes == 0 || !data || !b->memory) return true;
    if (bytes > b->size) bytes = b->size;
    void *mapped = NULL;
    CVK_CHECK(vkMapMemory(dev, b->memory, 0, bytes, 0, &mapped));
    memcpy(mapped, data, (size_t)bytes);
    vkUnmapMemory(dev, b->memory);
    return true;
}

static void cvk_destroy_buf(VkDevice dev, CraftGpuBuf *b) {
    if (b->buffer) vkDestroyBuffer(dev, b->buffer, NULL);
    if (b->memory) vkFreeMemory(dev, b->memory, NULL);
    memset(b, 0, sizeof(*b));
}

static bool cvk_upload_mesh(const CraftVk *c, const SimCraftMesh *src, CraftGpuMesh *dst) {
    VkMemoryPropertyFlags hf = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    VkDeviceSize vb_sz = (VkDeviceSize)src->vertex_count * sizeof(SimCraftVertex);
    VkDeviceSize ib_sz = (VkDeviceSize)src->index_count * sizeof(uint32_t);
    if (!cvk_create_buf(c, vb_sz, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, src->vertices, &dst->vb)) {
        return false;
    }
    if (!cvk_create_buf(c, ib_sz, VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hf, src->indices, &dst->ib)) {
        cvk_destroy_buf(c->device, &dst->vb);
        return false;
    }
    dst->index_count = src->index_count;
    return true;
}

static void cvk_destroy_mesh(VkDevice dev, CraftGpuMesh *m) {
    cvk_destroy_buf(dev, &m->vb);
    cvk_destroy_buf(dev, &m->ib);
    m->index_count = 0;
}

static void cvk_destroy_tex(VkDevice dev, CraftGpuTex *t) {
    if (t->view) vkDestroyImageView(dev, t->view, NULL);
    if (t->image) vkDestroyImage(dev, t->image, NULL);
    if (t->memory) vkFreeMemory(dev, t->memory, NULL);
    memset(t, 0, sizeof(*t));
}

static void cvk_bake_tile_range(uint32_t start, uint32_t end, uint32_t tid, void *ud) {
    (void)tid;
    SimCraftAtlas *atlas = (SimCraftAtlas *)ud;
    for (uint32_t t = start; t < end; ++t) {
        sim_craft_bake_tile(atlas, (SimCraftTileId)t);
    }
}

static bool cvk_generate_atlas_parallel(SimCraftAtlas *out, SimJobSystem *jobs) {
    if (!jobs || !jobs->initialized) {
        return sim_craft_generate_atlas(out);
    }
    memset(out, 0, sizeof(*out));
    const uint32_t sz = SIM_CRAFT_ATLAS_SIZE;
    size_t bytes = (size_t)sz * (size_t)sz * 4;
    out->albedo = (uint8_t *)malloc(bytes);
    out->normal = (uint8_t *)malloc(bytes);
    out->orm    = (uint8_t *)malloc(bytes);
    if (!out->albedo || !out->normal || !out->orm) {
        sim_craft_atlas_free(out);
        return false;
    }
    out->size = sz;
    sim_jobs_parallel_for(jobs, 16U, 1U, cvk_bake_tile_range, out);
    return true;
}

static bool cvk_upload_rgba_tex(const CraftVk *c, uint32_t w, uint32_t h,
                                const uint8_t *pixels, CraftGpuTex *out) {
    VkDeviceSize bytes = (VkDeviceSize)w * (VkDeviceSize)h * 4;
    CraftGpuBuf staging = {0};
    VkMemoryPropertyFlags hf = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!cvk_create_buf(c, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, hf, pixels, &staging)) {
        return false;
    }

    uint32_t max_dim = (w > h) ? w : h;
    uint32_t mips = 1;
    if (c->mip_blit_ok && max_dim > 1) {
        mips = (uint32_t)floor(log2((double)max_dim)) + 1U;
    }

    VkImageCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = VK_FORMAT_R8G8B8A8_UNORM;
    ici.extent.width = w;
    ici.extent.height = h;
    ici.extent.depth = 1;
    ici.mipLevels = mips;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                ((mips > 1) ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0U);
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    if (vkCreateImage(c->device, &ici, NULL, &out->image) != VK_SUCCESS) {
        cvk_destroy_buf(c->device, &staging);
        return false;
    }

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(c->device, out->image, &req);
    uint32_t mt = cvk_find_mem(c->phys, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mt == UINT32_MAX) {
        cvk_destroy_buf(c->device, &staging);
        cvk_destroy_tex(c->device, out);
        return false;
    }

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(c->device, &mai, NULL, &out->memory) != VK_SUCCESS ||
        vkBindImageMemory(c->device, out->image, out->memory, 0) != VK_SUCCESS) {
        cvk_destroy_buf(c->device, &staging);
        cvk_destroy_tex(c->device, out);
        return false;
    }

    VkCommandBufferAllocateInfo cbai = {0};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = c->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    if (vkAllocateCommandBuffers(c->device, &cbai, &cmd) != VK_SUCCESS) {
        cvk_destroy_buf(c->device, &staging);
        cvk_destroy_tex(c->device, out);
        return false;
    }

    VkCommandBufferBeginInfo cbi = {0};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &cbi);

    VkImageMemoryBarrier bar = {0};
    bar.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    bar.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    bar.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    bar.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    bar.image = out->image;
    bar.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    bar.subresourceRange.levelCount = mips;
    bar.subresourceRange.layerCount = 1;
    bar.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0, 0, NULL, 0, NULL, 1, &bar);

    VkBufferImageCopy region = {0};
    region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    region.imageSubresource.layerCount = 1;
    region.imageExtent.width = w;
    region.imageExtent.height = h;
    region.imageExtent.depth = 1;
    vkCmdCopyBufferToImage(cmd, staging.buffer, out->image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

    int32_t mw = (int32_t)w, mh = (int32_t)h;
    bar.subresourceRange.levelCount = 1;
    for (uint32_t i = 1; i < mips; ++i) {
        bar.subresourceRange.baseMipLevel = i - 1;
        bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        bar.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        bar.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        bar.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             0, 0, NULL, 0, NULL, 1, &bar);

        int32_t nw = (mw > 1) ? (mw / 2) : 1;
        int32_t nh = (mh > 1) ? (mh / 2) : 1;
        VkImageBlit blit = {0};
        blit.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        blit.srcSubresource.mipLevel = i - 1;
        blit.srcSubresource.layerCount = 1;
        blit.srcOffsets[1].x = mw; blit.srcOffsets[1].y = mh; blit.srcOffsets[1].z = 1;
        blit.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        blit.dstSubresource.mipLevel = i;
        blit.dstSubresource.layerCount = 1;
        blit.dstOffsets[1].x = nw; blit.dstOffsets[1].y = nh; blit.dstOffsets[1].z = 1;
        vkCmdBlitImage(cmd, out->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                       out->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit, VK_FILTER_LINEAR);

        bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        bar.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        bar.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        bar.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0, 0, NULL, 0, NULL, 1, &bar);
        mw = nw; mh = nh;
    }

    bar.subresourceRange.baseMipLevel = mips - 1;
    bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    bar.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    bar.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    bar.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                         0, 0, NULL, 0, NULL, 1, &bar);

    vkEndCommandBuffer(cmd);
    VkSubmitInfo si = {0};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    VkResult sub = vkQueueSubmit(c->graphics_queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(c->graphics_queue);
    vkFreeCommandBuffers(c->device, c->cmd_pool, 1, &cmd);
    cvk_destroy_buf(c->device, &staging);
    if (sub != VK_SUCCESS) { cvk_destroy_tex(c->device, out); return false; }

    out->mip_levels = mips;
    VkImageViewCreateInfo vci = {0};
    vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vci.image = out->image;
    vci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vci.format = VK_FORMAT_R8G8B8A8_UNORM;
    vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    vci.subresourceRange.levelCount = mips;
    vci.subresourceRange.layerCount = 1;
    CVK_CHECK(vkCreateImageView(c->device, &vci, NULL, &out->view));
    return true;
}

static VkFormat cvk_pick_shadow_format(VkPhysicalDevice phys, bool *out_linear_ok) {
    const VkFormat cands[3] = {
        VK_FORMAT_D32_SFLOAT,
        VK_FORMAT_D16_UNORM,
        VK_FORMAT_D24_UNORM_S8_UINT
    };
    const VkFormatFeatureFlags req_lin =
        VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT |
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
    const VkFormatFeatureFlags req_min =
        VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT |
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT;

    for (int i = 0; i < 3; ++i) {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(phys, cands[i], &fp);
        if ((fp.optimalTilingFeatures & req_lin) == req_lin) {
            *out_linear_ok = true;
            return cands[i];
        }
    }
    for (int i = 0; i < 3; ++i) {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(phys, cands[i], &fp);
        if ((fp.optimalTilingFeatures & req_min) == req_min) {
            *out_linear_ok = false;
            return cands[i];
        }
    }
    *out_linear_ok = false;
    return VK_FORMAT_D32_SFLOAT;
}

static bool cvk_init_shadow_resources(CraftVk *c) {
    bool linear_ok = false;
    c->shadow_format = cvk_pick_shadow_format(c->phys, &linear_ok);

    VkImageCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = c->shadow_format;
    ici.extent.width = SIM_SHADOW_MAP_SIZE;
    ici.extent.height = SIM_SHADOW_MAP_SIZE;
    ici.extent.depth = 1;
    ici.mipLevels = 1;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    CVK_CHECK(vkCreateImage(c->device, &ici, NULL, &c->shadow_image));

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(c->device, c->shadow_image, &req);
    uint32_t mt = cvk_find_mem(c->phys, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mt == UINT32_MAX) return false;

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    CVK_CHECK(vkAllocateMemory(c->device, &mai, NULL, &c->shadow_memory));
    CVK_CHECK(vkBindImageMemory(c->device, c->shadow_image, c->shadow_memory, 0));

    VkImageViewCreateInfo vci = {0};
    vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vci.image = c->shadow_image;
    vci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vci.format = c->shadow_format;
    vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
    vci.subresourceRange.levelCount = 1;
    vci.subresourceRange.layerCount = 1;
    CVK_CHECK(vkCreateImageView(c->device, &vci, NULL, &c->shadow_view));

    /* Hardware PCF sampler2DShadow for VideoCore VII (V3D) & Android */
    VkSamplerCreateInfo sci = {0};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = linear_ok ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
    sci.minFilter = linear_ok ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.compareEnable = VK_TRUE;
    sci.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
    sci.anisotropyEnable = VK_FALSE;
    sci.maxAnisotropy = 1.0f;
    sci.minLod = 0.0f;
    sci.maxLod = 1.0f;
    sci.borderColor = VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE;
    CVK_CHECK(vkCreateSampler(c->device, &sci, NULL, &c->shadow_sampler));

    VkAttachmentDescription depth_att = {0};
    depth_att.format = c->shadow_format;
    depth_att.samples = VK_SAMPLE_COUNT_1_BIT;
    depth_att.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth_att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    depth_att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    depth_att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth_att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    depth_att.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

    VkAttachmentReference depth_ref = { 0, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
    VkSubpassDescription subpass = {0};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.pDepthStencilAttachment = &depth_ref;

    VkSubpassDependency deps[2];
    memset(deps, 0, sizeof(deps));
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
    deps[0].dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[0].dependencyFlags = VK_DEPENDENCY_BY_REGION_BIT;

    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    deps[1].dependencyFlags = VK_DEPENDENCY_BY_REGION_BIT;

    VkRenderPassCreateInfo rpci = {0};
    rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rpci.attachmentCount = 1;
    rpci.pAttachments = &depth_att;
    rpci.subpassCount = 1;
    rpci.pSubpasses = &subpass;
    rpci.dependencyCount = 2;
    rpci.pDependencies = deps;
    CVK_CHECK(vkCreateRenderPass(c->device, &rpci, NULL, &c->shadow_render_pass));

    VkFramebufferCreateInfo fci = {0};
    fci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fci.renderPass = c->shadow_render_pass;
    fci.attachmentCount = 1;
    fci.pAttachments = &c->shadow_view;
    fci.width = SIM_SHADOW_MAP_SIZE;
    fci.height = SIM_SHADOW_MAP_SIZE;
    fci.layers = 1;
    CVK_CHECK(vkCreateFramebuffer(c->device, &fci, NULL, &c->shadow_framebuffer));

    /* Clear & transition shadow map once to READ_ONLY_OPTIMAL */
    VkCommandBufferAllocateInfo cbai = {0};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = c->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    CVK_CHECK(vkAllocateCommandBuffers(c->device, &cbai, &cmd));

    VkCommandBufferBeginInfo cbi = {0};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &cbi);

    VkClearValue clr = {0};
    clr.depthStencil.depth = 1.0f;
    VkRenderPassBeginInfo rpbi = {0};
    rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpbi.renderPass = c->shadow_render_pass;
    rpbi.framebuffer = c->shadow_framebuffer;
    rpbi.renderArea.extent.width = SIM_SHADOW_MAP_SIZE;
    rpbi.renderArea.extent.height = SIM_SHADOW_MAP_SIZE;
    rpbi.clearValueCount = 1;
    rpbi.pClearValues = &clr;
    vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdEndRenderPass(cmd);
    vkEndCommandBuffer(cmd);

    VkSubmitInfo si = {0};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    CVK_CHECK(vkQueueSubmit(c->graphics_queue, 1, &si, VK_NULL_HANDLE));
    vkQueueWaitIdle(c->graphics_queue);
    vkFreeCommandBuffers(c->device, c->cmd_pool, 1, &cmd);
    return true;
}

static bool cvk_init_descriptors_and_pipelines(CraftVk *c, VkRenderPass main_render_pass, const char *shader_dir) {
    /* 1. Descriptor layout: binding 0 = ShadowUBO, 1..3 = PBR Atlas, 4 = Shadow, 5 = TerrainDetail */
    VkDescriptorSetLayoutBinding b[7];
    memset(b, 0, sizeof(b));
    b[0].binding = 0;
    b[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    b[0].descriptorCount = 1;
    b[0].stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    for (uint32_t i = 1; i < 7; ++i) {
        b[i].binding = i;
        b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        b[i].descriptorCount = 1;
        b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }

    VkDescriptorSetLayoutCreateInfo dlci = {0};
    dlci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dlci.bindingCount = 7;
    dlci.pBindings = b;
    CVK_CHECK(vkCreateDescriptorSetLayout(c->device, &dlci, NULL, &c->desc_layout));

    VkDescriptorPoolSize ps[2];
    ps[0].type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    ps[0].descriptorCount = CRAFT_VK_FRAMES;
    ps[1].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    ps[1].descriptorCount = CRAFT_VK_FRAMES * 6;

    VkDescriptorPoolCreateInfo dpci = {0};
    dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpci.maxSets = CRAFT_VK_FRAMES;
    dpci.poolSizeCount = 2;
    dpci.pPoolSizes = ps;
    CVK_CHECK(vkCreateDescriptorPool(c->device, &dpci, NULL, &c->desc_pool));

    VkDescriptorSetLayout layouts[CRAFT_VK_FRAMES];
    for (uint32_t i = 0; i < CRAFT_VK_FRAMES; ++i) layouts[i] = c->desc_layout;

    VkDescriptorSetAllocateInfo dsai = {0};
    dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsai.descriptorPool = c->desc_pool;
    dsai.descriptorSetCount = CRAFT_VK_FRAMES;
    dsai.pSetLayouts = layouts;
    CVK_CHECK(vkAllocateDescriptorSets(c->device, &dsai, c->desc_sets));

    SimCraftShadowUBO init_ubo;
    memset(&init_ubo, 0, sizeof(init_ubo));
    Mat4f id = mat4f_identity();
    memcpy(init_ubo.light_mvp[0], id.m, sizeof(id.m));
    memcpy(init_ubo.light_mvp[1], id.m, sizeof(id.m));

    VkMemoryPropertyFlags hf = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (uint32_t f = 0; f < CRAFT_VK_FRAMES; ++f) {
        if (!cvk_create_buf(c, sizeof(SimCraftShadowUBO), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                            hf, &init_ubo, &c->shadow_ubo[f])) {
            return false;
        }

        VkDescriptorBufferInfo bi = { c->shadow_ubo[f].buffer, 0, sizeof(SimCraftShadowUBO) };
        VkDescriptorImageInfo ii[6];
        memset(ii, 0, sizeof(ii));
        ii[0].sampler = c->atlas_sampler;          ii[0].imageView = c->atlas_albedo.view;   ii[0].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        ii[1].sampler = c->atlas_sampler;          ii[1].imageView = c->atlas_normal.view;   ii[1].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        ii[2].sampler = c->atlas_sampler;          ii[2].imageView = c->atlas_orm.view;      ii[2].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        ii[3].sampler = c->shadow_sampler;         ii[3].imageView = c->shadow_view;         ii[3].imageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
        ii[4].sampler = c->terrain_detail_sampler; ii[4].imageView = c->terrain_detail.view; ii[4].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        ii[5].sampler = c->terrain_detail_sampler; ii[5].imageView = c->terrain_macro.view;  ii[5].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        VkWriteDescriptorSet w[7];
        memset(w, 0, sizeof(w));
        w[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[0].dstSet = c->desc_sets[f];
        w[0].dstBinding = 0;
        w[0].descriptorCount = 1;
        w[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        w[0].pBufferInfo = &bi;

        for (uint32_t k = 0; k < 6; ++k) {
            w[k + 1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k + 1].dstSet = c->desc_sets[f];
            w[k + 1].dstBinding = k + 1;
            w[k + 1].descriptorCount = 1;
            w[k + 1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            w[k + 1].pImageInfo = &ii[k];
        }
        vkUpdateDescriptorSets(c->device, 7, w, 0, NULL);
    }

    /* 2. Vertex input for SimCraftVertex (48 bytes) */
    VkVertexInputBindingDescription vbind = { 0, sizeof(SimCraftVertex), VK_VERTEX_INPUT_RATE_VERTEX };
    VkVertexInputAttributeDescription vattr[4];
    memset(vattr, 0, sizeof(vattr));
    vattr[0].location = 0; vattr[0].format = VK_FORMAT_R32G32B32_SFLOAT;    vattr[0].offset = (uint32_t)offsetof(SimCraftVertex, pos);
    vattr[1].location = 1; vattr[1].format = VK_FORMAT_R32G32B32_SFLOAT;    vattr[1].offset = (uint32_t)offsetof(SimCraftVertex, normal);
    vattr[2].location = 2; vattr[2].format = VK_FORMAT_R32G32B32A32_SFLOAT; vattr[2].offset = (uint32_t)offsetof(SimCraftVertex, tangent);
    vattr[3].location = 3; vattr[3].format = VK_FORMAT_R32G32_SFLOAT;       vattr[3].offset = (uint32_t)offsetof(SimCraftVertex, uv);

    VkPipelineVertexInputStateCreateInfo vi = {0};
    vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vi.vertexBindingDescriptionCount = 1;
    vi.pVertexBindingDescriptions = &vbind;
    vi.vertexAttributeDescriptionCount = 4;
    vi.pVertexAttributeDescriptions = vattr;

    VkPipelineInputAssemblyStateCreateInfo ia = {0};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineViewportStateCreateInfo vp = {0};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;

    VkDynamicState dyn_states[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkPipelineDynamicStateCreateInfo dyn = {0};
    dyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dyn.dynamicStateCount = 2;
    dyn.pDynamicStates = dyn_states;

    VkPipelineMultisampleStateCreateInfo ms = {0};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    /* 3. Shadow Pipeline (depth-only, shadow.vert.spv) */
    VkShaderModule sh_vs = VK_NULL_HANDLE;
    if (!cvk_load_shader(c->device, shader_dir, "shadow.vert.spv", &sh_vs)) return false;

    VkPushConstantRange sh_pcr = { VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(SimShadowPush) };
    VkPipelineLayoutCreateInfo sh_plci = {0};
    sh_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    sh_plci.pushConstantRangeCount = 1;
    sh_plci.pPushConstantRanges = &sh_pcr;
    if (vkCreatePipelineLayout(c->device, &sh_plci, NULL, &c->shadow_pipe_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(c->device, sh_vs, NULL);
        return false;
    }

    VkPipelineShaderStageCreateInfo sh_stage = {0};
    sh_stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    sh_stage.stage = VK_SHADER_STAGE_VERTEX_BIT;
    sh_stage.module = sh_vs;
    sh_stage.pName = "main";

    VkPipelineRasterizationStateCreateInfo sh_rs = {0};
    sh_rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    sh_rs.polygonMode = VK_POLYGON_MODE_FILL;
    sh_rs.cullMode = VK_CULL_MODE_BACK_BIT;
    sh_rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    sh_rs.depthBiasEnable = VK_TRUE;
    sh_rs.depthBiasConstantFactor = 1.15f;
    sh_rs.depthBiasSlopeFactor = 1.45f;
    sh_rs.lineWidth = 1.0f;

    VkPipelineDepthStencilStateCreateInfo sh_ds = {0};
    sh_ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    sh_ds.depthTestEnable = VK_TRUE;
    sh_ds.depthWriteEnable = VK_TRUE;
    sh_ds.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;

    VkPipelineColorBlendStateCreateInfo sh_cb = {0};
    sh_cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;

    VkGraphicsPipelineCreateInfo sh_pci = {0};
    sh_pci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    sh_pci.stageCount = 1;
    sh_pci.pStages = &sh_stage;
    sh_pci.pVertexInputState = &vi;
    sh_pci.pInputAssemblyState = &ia;
    sh_pci.pViewportState = &vp;
    sh_pci.pRasterizationState = &sh_rs;
    sh_pci.pMultisampleState = &ms;
    sh_pci.pDepthStencilState = &sh_ds;
    sh_pci.pColorBlendState = &sh_cb;
    sh_pci.pDynamicState = &dyn;
    sh_pci.layout = c->shadow_pipe_layout;
    sh_pci.renderPass = c->shadow_render_pass;
    sh_pci.subpass = 0;

    VkResult r_sh = vkCreateGraphicsPipelines(c->device, VK_NULL_HANDLE, 1, &sh_pci, NULL, &c->shadow_pipeline);
    vkDestroyShaderModule(c->device, sh_vs, NULL);
    if (r_sh != VK_SUCCESS) return false;

    /* 4. Cook-Torrance PBR Craft Pipeline (vessel.vert.spv + vessel.frag.spv) */
    VkShaderModule pbr_vs = VK_NULL_HANDLE, pbr_fs = VK_NULL_HANDLE;
    if (!cvk_load_shader(c->device, shader_dir, "vessel.vert.spv", &pbr_vs) ||
        !cvk_load_shader(c->device, shader_dir, "vessel.frag.spv", &pbr_fs)) {
        if (pbr_vs) vkDestroyShaderModule(c->device, pbr_vs, NULL);
        if (pbr_fs) vkDestroyShaderModule(c->device, pbr_fs, NULL);
        return false;
    }

    VkPushConstantRange pbr_pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimCraftPush) };
    VkPipelineLayoutCreateInfo pbr_plci = {0};
    pbr_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pbr_plci.setLayoutCount = 1;
    pbr_plci.pSetLayouts = &c->desc_layout;
    pbr_plci.pushConstantRangeCount = 1;
    pbr_plci.pPushConstantRanges = &pbr_pcr;
    if (vkCreatePipelineLayout(c->device, &pbr_plci, NULL, &c->pbr_pipe_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(c->device, pbr_vs, NULL);
        vkDestroyShaderModule(c->device, pbr_fs, NULL);
        return false;
    }

    VkPipelineShaderStageCreateInfo pbr_stages[2];
    memset(pbr_stages, 0, sizeof(pbr_stages));
    pbr_stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    pbr_stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    pbr_stages[0].module = pbr_vs;
    pbr_stages[0].pName = "main";
    pbr_stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    pbr_stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    pbr_stages[1].module = pbr_fs;
    pbr_stages[1].pName = "main";

    VkPipelineRasterizationStateCreateInfo pbr_rs = {0};
    pbr_rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    pbr_rs.polygonMode = VK_POLYGON_MODE_FILL;
    pbr_rs.cullMode = VK_CULL_MODE_BACK_BIT;
    pbr_rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    pbr_rs.lineWidth = 1.0f;

    VkPipelineDepthStencilStateCreateInfo pbr_ds = {0};
    pbr_ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    pbr_ds.depthTestEnable = VK_TRUE;
    pbr_ds.depthWriteEnable = VK_TRUE;
    pbr_ds.depthCompareOp = VK_COMPARE_OP_LESS;

    VkPipelineColorBlendAttachmentState cb_att = {0};
    cb_att.blendEnable = VK_TRUE;
    cb_att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    cb_att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_att.colorBlendOp = VK_BLEND_OP_ADD;
    cb_att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_att.alphaBlendOp = VK_BLEND_OP_ADD;
    cb_att.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                            VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo pbr_cb = {0};
    pbr_cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    pbr_cb.attachmentCount = 1;
    pbr_cb.pAttachments = &cb_att;

    VkGraphicsPipelineCreateInfo pbr_pci = {0};
    pbr_pci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    pbr_pci.stageCount = 2;
    pbr_pci.pStages = pbr_stages;
    pbr_pci.pVertexInputState = &vi;
    pbr_pci.pInputAssemblyState = &ia;
    pbr_pci.pViewportState = &vp;
    pbr_pci.pRasterizationState = &pbr_rs;
    pbr_pci.pMultisampleState = &ms;
    pbr_pci.pDepthStencilState = &pbr_ds;
    pbr_pci.pColorBlendState = &pbr_cb;
    pbr_pci.pDynamicState = &dyn;
    pbr_pci.layout = c->pbr_pipe_layout;
    pbr_pci.renderPass = main_render_pass;
    pbr_pci.subpass = 0;

    VkResult r_pbr = vkCreateGraphicsPipelines(c->device, VK_NULL_HANDLE, 1, &pbr_pci, NULL, &c->pbr_pipeline);
    vkDestroyShaderModule(c->device, pbr_vs, NULL);
    vkDestroyShaderModule(c->device, pbr_fs, NULL);
    if (r_pbr != VK_SUCCESS) return false;

    /* 4b. Dedicated Lightweight Planetary Terrain Pipeline (terrain.vert.spv + terrain.frag.spv) */
    VkShaderModule ter_vs = VK_NULL_HANDLE, ter_fs = VK_NULL_HANDLE;
    if (!cvk_load_shader(c->device, shader_dir, "terrain.vert.spv", &ter_vs) ||
        !cvk_load_shader(c->device, shader_dir, "terrain.frag.spv", &ter_fs)) {
        if (ter_vs) vkDestroyShaderModule(c->device, ter_vs, NULL);
        if (ter_fs) vkDestroyShaderModule(c->device, ter_fs, NULL);
        return false;
    }
    pbr_stages[0].module = ter_vs;
    pbr_stages[1].module = ter_fs;
    VkResult r_ter = vkCreateGraphicsPipelines(c->device, VK_NULL_HANDLE, 1, &pbr_pci, NULL, &c->terrain_pipeline);
    vkDestroyShaderModule(c->device, ter_vs, NULL);
    vkDestroyShaderModule(c->device, ter_fs, NULL);
    if (r_ter != VK_SUCCESS) return false;

    /* 5. Soft Depth-Tested 3D Particle Pipeline (unlit.vert/frag + Screen blend) */
    VkShaderModule pt_vs = VK_NULL_HANDLE, pt_fs = VK_NULL_HANDLE;
    if (!cvk_load_shader(c->device, shader_dir, "unlit.vert.spv", &pt_vs) ||
        !cvk_load_shader(c->device, shader_dir, "unlit.frag.spv", &pt_fs)) {
        if (pt_vs) vkDestroyShaderModule(c->device, pt_vs, NULL);
        if (pt_fs) vkDestroyShaderModule(c->device, pt_fs, NULL);
        return false;
    }

    VkPushConstantRange pt_pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimUnlitPush) };
    VkPipelineLayoutCreateInfo pt_plci = {0};
    pt_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pt_plci.pushConstantRangeCount = 1;
    pt_plci.pPushConstantRanges = &pt_pcr;
    if (vkCreatePipelineLayout(c->device, &pt_plci, NULL, &c->particle_pipe_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(c->device, pt_vs, NULL);
        vkDestroyShaderModule(c->device, pt_fs, NULL);
        return false;
    }

    VkVertexInputBindingDescription pbind = { 0, sizeof(SimVertex), VK_VERTEX_INPUT_RATE_VERTEX };
    VkVertexInputAttributeDescription pattr[3];
    memset(pattr, 0, sizeof(pattr));
    pattr[0].location = 0; pattr[0].format = VK_FORMAT_R32G32B32_SFLOAT; pattr[0].offset = (uint32_t)offsetof(SimVertex, pos);
    pattr[1].location = 1; pattr[1].format = VK_FORMAT_R32G32B32_SFLOAT; pattr[1].offset = (uint32_t)offsetof(SimVertex, normal);
    pattr[2].location = 2; pattr[2].format = VK_FORMAT_R32G32B32_SFLOAT; pattr[2].offset = (uint32_t)offsetof(SimVertex, color);
    VkPipelineVertexInputStateCreateInfo pvi = {0};
    pvi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    pvi.vertexBindingDescriptionCount = 1; pvi.pVertexBindingDescriptions = &pbind;
    pvi.vertexAttributeDescriptionCount = 3; pvi.pVertexAttributeDescriptions = pattr;

    pbr_stages[0].module = pt_vs;
    pbr_stages[1].module = pt_fs;
    pbr_rs.cullMode = VK_CULL_MODE_NONE;
    pbr_ds.depthTestEnable = VK_TRUE;
    pbr_ds.depthWriteEnable = VK_FALSE;

    /* Screen blend (ONE + ONE_MINUS_SRC_COLOR): seamless soft smoke clouds + glowing sparks */
    cb_att.blendEnable = VK_TRUE;
    cb_att.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_COLOR;
    cb_att.colorBlendOp = VK_BLEND_OP_ADD;
    cb_att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_att.alphaBlendOp = VK_BLEND_OP_ADD;

    pbr_pci.pVertexInputState = &pvi;
    pbr_pci.layout = c->particle_pipe_layout;

    VkResult r_pt = vkCreateGraphicsPipelines(c->device, VK_NULL_HANDLE, 1, &pbr_pci, NULL, &c->particle_pipeline);

    /* Volumetric lit smoke/steam/dust pipeline (SRC_ALPHA + ONE_MINUS_SRC_ALPHA) */
    cb_att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    cb_att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_att.colorBlendOp = VK_BLEND_OP_ADD;
    cb_att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_att.alphaBlendOp = VK_BLEND_OP_ADD;
    VkResult r_sm = vkCreateGraphicsPipelines(c->device, VK_NULL_HANDLE, 1, &pbr_pci, NULL, &c->smoke_pipeline);

    vkDestroyShaderModule(c->device, pt_vs, NULL);
    vkDestroyShaderModule(c->device, pt_fs, NULL);
    return (r_pt == VK_SUCCESS && r_sm == VK_SUCCESS);
}

bool craft_vk_init_ex(CraftVk *c,
                      VkPhysicalDevice phys,
                      VkDevice device,
                      VkQueue graphics_queue,
                      VkCommandPool cmd_pool,
                      VkRenderPass main_render_pass,
                      bool aniso_ok,
                      float max_aniso,
                      bool mip_blit_ok,
                      const char *shader_dir,
                      const SimVessel *vessel,
                      SimJobSystem *jobs) {
    memset(c, 0, sizeof(*c));
    c->phys = phys;
    c->device = device;
    c->graphics_queue = graphics_queue;
    c->cmd_pool = cmd_pool;
    c->aniso_ok = aniso_ok;
    c->max_aniso = max_aniso;
    c->mip_blit_ok = mip_blit_ok;

    /* 1. Parallel-baked 1024x1024 PBR Craft Atlas (Albedo, Normal, ORM) */
    SimCraftAtlas atlas = {0};
    if (!cvk_generate_atlas_parallel(&atlas, jobs)) return false;
    bool ok_atl =
        cvk_upload_rgba_tex(c, atlas.size, atlas.size, atlas.albedo, &c->atlas_albedo) &&
        cvk_upload_rgba_tex(c, atlas.size, atlas.size, atlas.normal, &c->atlas_normal) &&
        cvk_upload_rgba_tex(c, atlas.size, atlas.size, atlas.orm,    &c->atlas_orm);
    sim_craft_atlas_free(&atlas);
    if (!ok_atl) return false;

    VkSamplerCreateInfo asci = {0};
    asci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    asci.magFilter = VK_FILTER_LINEAR;
    asci.minFilter = VK_FILTER_LINEAR;
#ifdef __ANDROID__
    asci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
#else
    asci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
#endif
    asci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    asci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    asci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    asci.anisotropyEnable = aniso_ok ? VK_TRUE : VK_FALSE;
    asci.maxAnisotropy = aniso_ok ? max_aniso : 1.0f;
    asci.minLod = 0.0f;
    asci.maxLod = VK_LOD_CLAMP_NONE;
    asci.borderColor = VK_BORDER_COLOR_INT_OPAQUE_BLACK;
    CVK_CHECK(vkCreateSampler(c->device, &asci, NULL, &c->atlas_sampler));

    /* 1b. Seamless 512x512 Apollo regolith & rock detail texture (REPEAT + hardware mipmaps) */
    SimDetailTexture tdet = {0}, tmac = {0};
    if (!sim_terrain_generate_detail_tex(&tdet, SIM_TERRAIN_DETAIL_SIZE, jobs) ||
        !sim_terrain_generate_macro_tex(&tmac, SIM_TERRAIN_DETAIL_SIZE, jobs)) {
        sim_detail_texture_free(&tdet);
        sim_detail_texture_free(&tmac);
        return false;
    }
    bool ok_tdet = cvk_upload_rgba_tex(c, tdet.size, tdet.size, tdet.rgba, &c->terrain_detail) &&
                   cvk_upload_rgba_tex(c, tmac.size, tmac.size, tmac.rgba, &c->terrain_macro);
    sim_detail_texture_free(&tdet);
    sim_detail_texture_free(&tmac);
    if (!ok_tdet) return false;

    VkSamplerCreateInfo tsci = asci;
    tsci.mipmapMode   = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    tsci.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    tsci.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    tsci.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    tsci.mipLodBias   = -0.25f;
    CVK_CHECK(vkCreateSampler(c->device, &tsci, NULL, &c->terrain_detail_sampler));

    /* 2. Shadow map depth target, sampler2DShadow & render pass */
    if (!cvk_init_shadow_resources(c)) return false;

    /* 3. Descriptors, UBOs, Shadow, PBR & Particle pipelines */
    if (!cvk_init_descriptors_and_pipelines(c, main_render_pass, shader_dir)) return false;

    /* 4. Pre-allocate double-buffered dynamic active-vessel & particle VBs (zero frame malloc) */
    VkMemoryPropertyFlags hf = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (uint32_t f = 0; f < CRAFT_VK_FRAMES; ++f) {
        if (!cvk_create_buf(c, (VkDeviceSize)CRAFT_ACTIVE_MAX_VERTS * sizeof(SimCraftVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->active_vb[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)CRAFT_ACTIVE_MAX_INDICES * sizeof(uint32_t),
                            VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hf, NULL, &c->active_ib[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)CRAFT_PARTICLE_MAX_VERTS * sizeof(SimVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->particle_vb[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)SIM_TERRAIN_MAX_VERTS * sizeof(SimTerrainVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->terrain_vb[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)SIM_TERRAIN_MAX_INDICES * sizeof(uint32_t),
                            VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hf, NULL, &c->terrain_ib[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)SIM_SCATTER_MAX_VERTS * sizeof(SimCraftVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->scatter_vb[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)SIM_SCATTER_MAX_INDICES * sizeof(uint32_t),
                            VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hf, NULL, &c->scatter_ib[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)CRAFT_IVA_MAX_VERTS * sizeof(SimCraftVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->iva_vb[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)CRAFT_IVA_MAX_INDICES * sizeof(uint32_t),
                            VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hf, NULL, &c->iva_ib[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)SIM_IVA_MAX_EMISSIVE_VERTS * sizeof(SimVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->iva_emissive_tri_vb[f]) ||
            !cvk_create_buf(c, (VkDeviceSize)SIM_IVA_MAX_EMISSIVE_LINES * sizeof(SimVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &c->iva_emissive_line_vb[f])) {
            return false;
        }
    }
    c->particle_scratch = (SimVertex *)calloc(CRAFT_PARTICLE_MAX_VERTS, sizeof(SimVertex));
    if (!c->particle_scratch) return false;
    c->active_cached_stage = -1;
    sim_terrain_patch_reset(&c->terrain_patch);
    sim_scatter_reset(&c->scatter_state);

    /* 5. Upload initial rocket & coastal spaceport meshes */
    if (vessel && !craft_vk_rebuild_vessel(c, vessel)) return false;

    SimCraftMesh pad_cpu = {0};
    if (!sim_craft_build_launchpad_mesh(&pad_cpu)) return false;
    bool ok_pad = cvk_upload_mesh(c, &pad_cpu, &c->pad_mesh);
    sim_craft_mesh_free(&pad_cpu);
    if (!ok_pad) return false;

    SimCraftMesh hangar_cpu;
    if (sim_craft_build_hangar_mesh(&hangar_cpu)) {
        bool ok_h = cvk_upload_mesh(c, &hangar_cpu, &c->hangar_mesh);
        sim_craft_mesh_free(&hangar_cpu);
        if (!ok_h) return false;
    }

    SimCraftMesh crater_cpu = {0};
    if (!sim_craft_build_crater_mesh(&crater_cpu)) return false;
    bool ok_cr = cvk_upload_mesh(c, &crater_cpu, &c->crater_mesh);
    sim_craft_mesh_free(&crater_cpu);
    return ok_cr;
}

bool craft_vk_init(CraftVk *c,
                   VkPhysicalDevice phys,
                   VkDevice device,
                   VkQueue graphics_queue,
                   VkCommandPool cmd_pool,
                   VkRenderPass main_render_pass,
                   bool aniso_ok,
                   float max_aniso,
                   bool mip_blit_ok,
                   const char *shader_dir,
                   const SimVessel *vessel) {
    return craft_vk_init_ex(c, phys, device, graphics_queue, cmd_pool, main_render_pass,
                            aniso_ok, max_aniso, mip_blit_ok, shader_dir, vessel, NULL);
}

bool craft_vk_rebuild_vessel(CraftVk *c, const SimVessel *vessel) {
    vkDeviceWaitIdle(c->device);
    cvk_destroy_mesh(c->device, &c->vessel_mesh);
    SimCraftMesh cpu = {0};
    if (!sim_craft_build_vessel_mesh(vessel, &cpu)) return false;
    bool ok = cvk_upload_mesh(c, &cpu, &c->vessel_mesh);
    sim_craft_mesh_free(&cpu);
    return ok;
}

bool craft_vk_update_shadows(CraftVk *c, uint32_t frame_idx, const SimCraftShadowUBO *ubo) {
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    return cvk_update_buf(c->device, &c->shadow_ubo[f], ubo, sizeof(SimCraftShadowUBO));
}

/* ============================================================================
 * Stage 5 Multi-Vessel, Live TVC & 3D Billboard Particle Synchronization
 * ============================================================================ */

typedef struct {
    uint16_t idx;
    float dist2;
} CvkPartSortItem;

static void cvk_build_particles_cpu(CraftVk *c, uint32_t f, const SimWorld *world,
                                    Vec3d cam_pos_m, const Mat4f *view_mat) {
    if (!c->particle_scratch || !view_mat) {
        c->particle_smoke_count[f] = 0;
        c->particle_vert_count[f] = 0;
        return;
    }

    Vec3d right = vec3d_make((double)view_mat->m[0], (double)view_mat->m[4], (double)view_mat->m[8]);
    Vec3d up    = vec3d_make((double)view_mat->m[1], (double)view_mat->m[5], (double)view_mat->m[9]);
    Vec3d fwd   = vec3d_make(-(double)view_mat->m[2], -(double)view_mat->m[6], -(double)view_mat->m[10]);

    /* Sun direction in camera billboard space for 3D spherical cloud shading in unlit.frag */
    const SimWorldEntity *act = sim_world_active_const(world);
    Vec3d ref_p = act ? act->vessel.pos_m : cam_pos_m;
    Vec3d sun_w = vec3d_norm(vec3d_sub(world->solar.bodies[SIM_BODY_SUN].pos_m, ref_p));
    c->smoke_sun_view[0] = (float)vec3d_dot(sun_w, right);
    c->smoke_sun_view[1] = (float)vec3d_dot(sun_w, up);
    c->smoke_sun_view[2] = (float)(-vec3d_dot(sun_w, fwd));
    c->smoke_sun_view[3] = (float)fmod(world->solar.sim_time_s, 1000.0);

    /* Active engine plume world position & intensity -> warm flickering underglow on nearby smoke! */
    bool has_plume_glow = false;
    Vec3d plume_wp = vec3d_make(0.0, 0.0, 0.0);
    float plume_int = 0.0f;
    float plume_rgb[3] = { 1.0f, 0.54f, 0.14f };
    if (act && act->vessel.current_thrust_n > 10.0) {
        Vec3d nose_w = quatd_rotate_vec3(act->vessel.att, vec3d_make(0.0, 1.0, 0.0));
        plume_wp = vec3d_sub(act->vessel.pos_m, vec3d_scale(nose_w, 4.5));
        float p_f = sim_clampf((float)act->vessel.atmo_pressure_atm, 0.0f, 1.0f);
        plume_int = sim_clampf((float)act->vessel.throttle * 1.65f, 0.30f, 1.75f);
        plume_rgb[0] = sim_lerpf(0.65f, 1.00f, p_f);
        plume_rgb[1] = sim_lerpf(0.76f, 0.54f, p_f);
        plume_rgb[2] = sim_lerpf(1.00f, 0.14f, p_f);
        has_plume_glow = true;
    }

    CvkPartSortItem smoke_list[CRAFT_MAX_RENDER_PARTS];
    CvkPartSortItem glow_list[CRAFT_MAX_RENDER_PARTS];
    uint32_t smoke_n = 0U, glow_n = 0U;

    for (uint32_t i = 0; i < SIM_WORLD_MAX_PARTICLES; ++i) {
        const SimParticle *p = &world->particles[i];
        if (!p->active || p->soi_body < 0 || p->soi_body >= SIM_BODY_COUNT) continue;
        Vec3d wp = vec3d_add(world->solar.bodies[p->soi_body].pos_m, p->rel_pos_m);
        Vec3d rel = vec3d_sub(wp, cam_pos_m);
        double d2 = vec3d_dot(rel, rel);
        if (d2 < 0.12 || d2 > 28000.0 * 28000.0) continue;

        bool is_glow = (p->kind == SIM_PARTICLE_PYRO_SPARK ||
                        p->kind == SIM_PARTICLE_REENTRY_PLASMA ||
                        p->kind == SIM_PARTICLE_RCS_GAS);
        if (is_glow) {
            if (glow_n < CRAFT_MAX_RENDER_PARTS) {
                glow_list[glow_n].idx = (uint16_t)i;
                glow_list[glow_n].dist2 = (float)d2;
                glow_n++;
            }
        } else {
            if (smoke_n < CRAFT_MAX_RENDER_PARTS) {
                smoke_list[smoke_n].idx = (uint16_t)i;
                smoke_list[smoke_n].dist2 = (float)d2;
                smoke_n++;
            }
        }
    }

    /* Back-to-front shell sort on smoke clouds (clean alpha layering, < 0.05 ms for <= 512 puffs) */
    for (uint32_t gap = smoke_n >> 1; gap > 0U; gap >>= 1) {
        for (uint32_t i = gap; i < smoke_n; ++i) {
            CvkPartSortItem tmp = smoke_list[i];
            uint32_t j = i;
            while (j >= gap && smoke_list[j - gap].dist2 < tmp.dist2) {
                smoke_list[j] = smoke_list[j - gap];
                j -= gap;
            }
            smoke_list[j] = tmp;
        }
    }

    uint32_t vc = 0;
    const uint32_t max_parts = CRAFT_MAX_RENDER_PARTS;
    uint32_t emitted = 0;

    for (int pass = 0; pass < 2; ++pass) {
        bool is_smoke_pass = (pass == 0);
        const CvkPartSortItem *list = is_smoke_pass ? smoke_list : glow_list;
        uint32_t cnt = is_smoke_pass ? smoke_n : glow_n;

        for (uint32_t li = 0; li < cnt && emitted < max_parts; ++li) {
            uint32_t idx = list[li].idx;
            const SimParticle *p = &world->particles[idx];
            const SimCelestialBody *b = &world->solar.bodies[p->soi_body];
            Vec3d wp = vec3d_add(b->pos_m, p->rel_pos_m);
            Vec3d rel = vec3d_sub(wp, cam_pos_m);

            float life = sim_clampf(1.0f - (p->age_s / fmaxf(p->max_age_s, 0.05f)), 0.0f, 1.0f);
            float fade_in = 0.35f + 0.65f * sim_smoothstepf(0.0f, 0.05f, 1.0f - life);
            float alpha = p->color[3] * fade_in * (is_smoke_pass ? (life * sqrtf(life)) : (life * 1.15f));
            if (alpha < 0.015f) continue;

            float cr = p->color[0], cg = p->color[1], cb = p->color[2];
            if (is_smoke_pass) {
                Vec3d up_p = vec3d_norm(p->rel_pos_m);
                float day_lit = sim_smoothstepf(-0.16f, 0.24f, (float)vec3d_dot(up_p, sun_w));
                float sun_mul = 0.04f + 0.96f * day_lit;
                cr *= sun_mul;
                cg *= sun_mul;
                cb *= sun_mul;

                /* Warm flickering orange firelight illuminating exhaust steam & dust from inside! */
                if (has_plume_glow) {
                    Vec3d dp = vec3d_sub(wp, plume_wp);
                    double d2p = vec3d_dot(dp, dp);
                    if (d2p < 85.0 * 85.0) {
                        float glow = plume_int / (1.0f + (float)d2p * 0.0075f);
                        float alb_l = sim_clampf(0.32f + 0.62f * p->color[0], 0.28f, 0.95f);
                        cr = fminf(cr + plume_rgb[0] * glow * alb_l, 1.0f);
                        cg = fminf(cg + plume_rgb[1] * glow * alb_l, 1.0f);
                        cb = fminf(cb + plume_rgb[2] * glow * alb_l, 1.0f);
                    }
                }
            } else {
                cr = sim_clampf(cr * alpha, 0.0f, 1.0f);
                cg = sim_clampf(cg * alpha, 0.0f, 1.0f);
                cb = sim_clampf(cb * alpha, 0.0f, 1.0f);
            }

            float spin_ang = (float)(idx * 73U & 255U) * (6.283185f / 256.0f) + p->age_s * (is_smoke_pass ? 0.35f : 0.0f);
            float cs = cosf(spin_ang), ss = sinf(spin_ang);
            float sz = p->size_m;
            Vec3d r_rot = vec3d_add(vec3d_scale(right, (double)(cs * sz)), vec3d_scale(up, (double)(ss * sz)));
            Vec3d u_rot = vec3d_add(vec3d_scale(right, (double)(-ss * sz)), vec3d_scale(up, (double)(cs * sz)));

            float cx = (float)rel.x, cy = (float)rel.y, cz = (float)rel.z;
            float rx = (float)r_rot.x, ry = (float)r_rot.y, rz = (float)r_rot.z;
            float ux = (float)u_rot.x, uy = (float)u_rot.y, uz = (float)u_rot.z;

            static const float qx[4] = { -1.0f,  1.0f,  1.0f, -1.0f };
            static const float qy[4] = { -1.0f, -1.0f,  1.0f,  1.0f };
            static const int   qi[6] = { 0, 1, 2, 0, 2, 3 };
            float packed_a = sim_clampf(alpha, 0.0f, 0.98f);

            for (int t = 0; t < 6; ++t) {
                int ci = qi[t];
                SimVertex *vt = &c->particle_scratch[vc++];
                vt->pos[0]    = cx + rx * qx[ci] + ux * qy[ci];
                vt->pos[1]    = cy + ry * qx[ci] + uy * qy[ci];
                vt->pos[2]    = cz + rz * qx[ci] + uz * qy[ci];
                vt->normal[0] = qx[ci];
                vt->normal[1] = qy[ci];
                vt->normal[2] = packed_a;
                vt->color[0]  = cr;
                vt->color[1]  = cg;
                vt->color[2]  = cb;
            }
            emitted++;
        }

        if (is_smoke_pass) {
            c->particle_smoke_count[f] = vc;
        }
    }

    c->particle_vert_count[f] = vc;
}

bool craft_vk_sync_world(CraftVk *c,
                         uint32_t frame_idx,
                         SimWorld *world,
                         Vec3d cam_pos_m,
                         const Mat4f *view_mat) {
    if (!c || !world) return true;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;

    /* 1. Active vessel live TVC + staging sync into double-buffered dynamic VB/IB (ZERO waitIdle!) */
    SimWorldEntity *act = sim_world_active(world);
    if (act) {
        bool tvc_moved =
            fabsf(act->tvc.pitch_rad - c->active_cached_tvc.pitch_rad) > 0.0025f ||
            fabsf(act->tvc.yaw_rad   - c->active_cached_tvc.yaw_rad)   > 0.0025f ||
            fabsf(act->tvc.roll_rad  - c->active_cached_tvc.roll_rad)  > 0.0025f;
        bool need_rebuild = act->vessel.mesh_dirty ||
                            act->id != c->active_cached_id ||
                            act->vessel.current_stage != c->active_cached_stage ||
                            tvc_moved ||
                            c->active_scratch.index_count == 0;

        if (need_rebuild) {
            sim_craft_mesh_free(&c->active_scratch);
            if (!sim_craft_build_vessel_mesh_sys(&act->vessel, &act->tvc, &world->solar, &c->active_scratch)) {
                return false;
            }
            c->active_cached_id    = act->id;
            c->active_cached_stage = act->vessel.current_stage;
            c->active_cached_tvc   = act->tvc;
            c->active_sync_dirty_mask = (1U << CRAFT_VK_FRAMES) - 1U;
            act->vessel.mesh_dirty = false;
        }

        if ((c->active_sync_dirty_mask & (1U << f)) != 0 && c->active_scratch.index_count > 0) {
            uint32_t vc = c->active_scratch.vertex_count;
            uint32_t ic = c->active_scratch.index_count;
            if (vc > CRAFT_ACTIVE_MAX_VERTS)   vc = CRAFT_ACTIVE_MAX_VERTS;
            if (ic > CRAFT_ACTIVE_MAX_INDICES) ic = CRAFT_ACTIVE_MAX_INDICES;
            if (!cvk_update_buf(c->device, &c->active_vb[f], c->active_scratch.vertices,
                                (VkDeviceSize)vc * sizeof(SimCraftVertex)) ||
                !cvk_update_buf(c->device, &c->active_ib[f], c->active_scratch.indices,
                                (VkDeviceSize)ic * sizeof(uint32_t))) {
                return false;
            }
            c->active_index_count[f] = ic;
            c->active_sync_dirty_mask &= ~(1U << f);
        }
    } else {
        /* Active vessel was destroyed/removed -> ensure zero ghost geometry or shadow! */
        c->active_index_count[f] = 0;
        c->active_cached_id = 0;
        c->active_cached_stage = -1;
        c->active_sync_dirty_mask = 0;
    }

    /* 2. Lazy static GPU mesh pool for nearby detached stages, boosters & other vessels (< 35 km) */
    bool waited_idle = false;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        SimWorldEntity *e = &world->entities[i];
        CraftEntityGpuSlot *slot = &c->entity_slots[i];

        if (!e->active || (int32_t)i == world->active_idx) {
            if (slot->mesh.index_count > 0 && (!e->active || slot->entity_id != e->id)) {
                if (!waited_idle) { vkDeviceWaitIdle(c->device); waited_idle = true; }
                cvk_destroy_mesh(c->device, &slot->mesh);
                slot->entity_id = 0;
                slot->built_stage = -1;
            }
            continue;
        }

        Vec3d rel = vec3d_sub(e->vessel.pos_m, cam_pos_m);
        double dist2 = vec3d_dot(rel, rel);
        if (dist2 > 35000.0 * 35000.0) continue;

        if (slot->entity_id != e->id || slot->built_stage != e->vessel.current_stage ||
            slot->mesh.index_count == 0 || e->vessel.mesh_dirty) {
            if (slot->mesh.index_count > 0) {
                if (!waited_idle) { vkDeviceWaitIdle(c->device); waited_idle = true; }
                cvk_destroy_mesh(c->device, &slot->mesh);
            }
            SimCraftMesh cpu = {0};
            if (!sim_craft_build_vessel_mesh_sys(&e->vessel, NULL, &world->solar, &cpu)) continue;
            bool ok = cvk_upload_mesh(c, &cpu, &slot->mesh);
            sim_craft_mesh_free(&cpu);
            if (!ok) return false;
            slot->entity_id = e->id;
            slot->built_stage = e->vessel.current_stage;
            e->vessel.mesh_dirty = false;
        }
    }

    /* 3. Build & upload 3D billboard particles for current frame */
    cvk_build_particles_cpu(c, f, world, cam_pos_m, view_mat);
    if (c->particle_vert_count[f] > 0) {
        if (!cvk_update_buf(c->device, &c->particle_vb[f], c->particle_scratch,
                            (VkDeviceSize)c->particle_vert_count[f] * sizeof(SimVertex))) {
            return false;
        }
    }
    return true;
}

/* ============================================================================
 * Command Recording (Shadow Pass, Pad, Multi-Vessel Entities & 3D Particles)
 * ============================================================================ */

static void cvk_draw_mesh(VkCommandBuffer cmd, const CraftGpuMesh *m) {
    VkDeviceSize off = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &m->vb.buffer, &off);
    vkCmdBindIndexBuffer(cmd, m->ib.buffer, 0, VK_INDEX_TYPE_UINT32);
    vkCmdDrawIndexed(cmd, m->index_count, 1, 0, 0, 0);
}

static void cvk_draw_active_buf(const CraftVk *c, VkCommandBuffer cmd, uint32_t f) {
    if (c->active_index_count[f] > 0) {
        VkDeviceSize off = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &c->active_vb[f].buffer, &off);
        vkCmdBindIndexBuffer(cmd, c->active_ib[f].buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, c->active_index_count[f], 1, 0, 0, 0);
    } else if (c->vessel_mesh.index_count > 0) {
        cvk_draw_mesh(cmd, &c->vessel_mesh);
    }
}

void craft_vk_record_shadow_pass(const CraftVk *c,
                                 VkCommandBuffer cmd,
                                 const SimCraftShadowUBO *ubo,
                                 bool draw_pad) {
    VkClearValue clr = {0};
    clr.depthStencil.depth = 1.0f;

    VkRenderPassBeginInfo rpbi = {0};
    rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpbi.renderPass = c->shadow_render_pass;
    rpbi.framebuffer = c->shadow_framebuffer;
    rpbi.renderArea.extent.width = SIM_SHADOW_MAP_SIZE;
    rpbi.renderArea.extent.height = SIM_SHADOW_MAP_SIZE;
    rpbi.clearValueCount = 1;
    rpbi.pClearValues = &clr;

    vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp = { 0.0f, 0.0f, (float)SIM_SHADOW_MAP_SIZE, (float)SIM_SHADOW_MAP_SIZE, 0.0f, 1.0f };
    VkRect2D sc = { {0, 0}, {SIM_SHADOW_MAP_SIZE, SIM_SHADOW_MAP_SIZE} };
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->shadow_pipeline);

    SimShadowPush sp;
    if (draw_pad && c->pad_mesh.index_count > 0) {
        memcpy(sp.light_mvp, ubo->light_mvp[1], sizeof(sp.light_mvp));
        vkCmdPushConstants(cmd, c->shadow_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(sp), &sp);
        cvk_draw_mesh(cmd, &c->pad_mesh);
    }
    if (c->vessel_mesh.index_count > 0) {
        memcpy(sp.light_mvp, ubo->light_mvp[0], sizeof(sp.light_mvp));
        vkCmdPushConstants(cmd, c->shadow_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(sp), &sp);
        cvk_draw_mesh(cmd, &c->vessel_mesh);
    }

    vkCmdEndRenderPass(cmd);
}

void craft_vk_record_shadow_pass_world(const CraftVk *c,
                                       VkCommandBuffer cmd,
                                       uint32_t frame_idx,
                                       const SimCraftShadowUBO *ubo,
                                       const SimWorld *world,
                                       Vec3d shadow_anchor_m,
                                       bool draw_pad) {
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    VkClearValue clr = {0};
    clr.depthStencil.depth = 1.0f;

    VkRenderPassBeginInfo rpbi = {0};
    rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpbi.renderPass = c->shadow_render_pass;
    rpbi.framebuffer = c->shadow_framebuffer;
    rpbi.renderArea.extent.width = SIM_SHADOW_MAP_SIZE;
    rpbi.renderArea.extent.height = SIM_SHADOW_MAP_SIZE;
    rpbi.clearValueCount = 1;
    rpbi.pClearValues = &clr;

    vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp = { 0.0f, 0.0f, (float)SIM_SHADOW_MAP_SIZE, (float)SIM_SHADOW_MAP_SIZE, 0.0f, 1.0f };
    VkRect2D sc = { {0, 0}, {SIM_SHADOW_MAP_SIZE, SIM_SHADOW_MAP_SIZE} };
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->shadow_pipeline);

    SimShadowPush sp;
    if (draw_pad && c->pad_mesh.index_count > 0) {
        memcpy(sp.light_mvp, ubo->light_mvp[1], sizeof(sp.light_mvp));
        vkCmdPushConstants(cmd, c->shadow_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(sp), &sp);
        cvk_draw_mesh(cmd, &c->pad_mesh);
    }
    if (c->active_index_count[f] > 0) {
        memcpy(sp.light_mvp, ubo->light_mvp[0], sizeof(sp.light_mvp));
        vkCmdPushConstants(cmd, c->shadow_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(sp), &sp);
        cvk_draw_active_buf(c, cmd, f);
    }
    if (world) {
        int cast_cnt = 0;
        for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS && cast_cnt < 14; ++i) {
            if ((int32_t)i == world->active_idx) continue;
            const SimWorldEntity *e = &world->entities[i];
            if (!e->active) continue;
            const CraftEntityGpuSlot *slot = &c->entity_slots[i];
            if (slot->mesh.index_count == 0 || slot->entity_id != e->id) continue;
            Vec3d da = vec3d_sub(e->vessel.pos_m, shadow_anchor_m);
            if (vec3d_dot(da, da) > 180.0 * 180.0) continue;

            Vec3d rel_l = vec3d_sub(e->vessel.pos_m, c->shadow_light_eye_m);
            Mat4f mod_l = mat4f_mul(mat4f_translate((float)rel_l.x, (float)rel_l.y, (float)rel_l.z),
                                    sim_mat4f_from_quatd(e->vessel.att));
            Mat4f e_lmvp = mat4f_mul(c->shadow_light_vp, mod_l);
            memcpy(sp.light_mvp, e_lmvp.m, sizeof(sp.light_mvp));
            vkCmdPushConstants(cmd, c->shadow_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(sp), &sp);
            cvk_draw_mesh(cmd, &slot->mesh);
            cast_cnt++;
        }
    }

    if (c->scatter_index_count[f] > 0 && c->terrain_patch.valid) {
        memcpy(sp.light_mvp, ubo->light_mvp[2], sizeof(sp.light_mvp));
        vkCmdPushConstants(cmd, c->shadow_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(sp), &sp);
        VkDeviceSize off_sc = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &c->scatter_vb[f].buffer, &off_sc);
        vkCmdBindIndexBuffer(cmd, c->scatter_ib[f].buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, c->scatter_index_count[f], 1, 0, 0, 0);
    }

    vkCmdEndRenderPass(cmd);
}

void craft_vk_draw_pad(const CraftVk *c, VkCommandBuffer cmd, uint32_t frame_idx, const SimCraftPush *pc) {
    if (c->pad_mesh.index_count == 0) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                            0, 1, &c->desc_sets[f], 0, NULL);
    vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimCraftPush), pc);
    cvk_draw_mesh(cmd, &c->pad_mesh);
}

void craft_vk_draw_hangar(const CraftVk *c, VkCommandBuffer cmd, uint32_t frame_idx, const SimCraftPush *pc) {
    if (c->hangar_mesh.index_count == 0) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                            0, 1, &c->desc_sets[f], 0, NULL);
    vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimCraftPush), pc);
    cvk_draw_mesh(cmd, &c->hangar_mesh);
}

void craft_vk_draw_vessel(const CraftVk *c, VkCommandBuffer cmd, uint32_t frame_idx, const SimCraftPush *pc) {
    if (c->vessel_mesh.index_count == 0) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                            0, 1, &c->desc_sets[f], 0, NULL);
    vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimCraftPush), pc);
    cvk_draw_mesh(cmd, &c->vessel_mesh);
}

void craft_vk_draw_world_entities(const CraftVk *c,
                                  VkCommandBuffer cmd,
                                  uint32_t frame_idx,
                                  const SimWorld *world,
                                  Vec3d cam_pos_m,
                                  const Mat4f *vp_local,
                                  Vec3d sun_pos_m,
                                  bool run_shadows,
                                  float time_s) {
    if (!c || !world || !vp_local) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                            0, 1, &c->desc_sets[f], 0, NULL);

    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        const SimWorldEntity *e = &world->entities[i];
        if (!e->active) continue;
        bool is_act = ((int32_t)i == world->active_idx);
        const CraftEntityGpuSlot *slot = &c->entity_slots[i];

        if (!is_act && (slot->mesh.index_count == 0 || slot->entity_id != e->id)) {
            continue;
        }

        const SimVessel *v = &e->vessel;
        Vec3d rel = vec3d_sub(v->pos_m, cam_pos_m);
        if (!is_act && vec3d_dot(rel, rel) > 35000.0 * 35000.0) continue;

        Mat4f model = mat4f_mul(
            mat4f_translate((float)rel.x, (float)rel.y, (float)rel.z),
            sim_mat4f_from_quatd(v->att));
        Mat4f mvp = mat4f_mul(*vp_local, model);

        Vec3d sun_dir_w   = vec3d_norm(vec3d_sub(sun_pos_m, v->pos_m));
        Vec3d planet_up_w = vec3d_norm(v->rel_pos_m);
        Quatd inv_q       = sim_quatd_conj(v->att);
        Vec3d l_loc       = quatd_rotate_vec3(inv_q, sun_dir_w);
        Vec3d c_loc       = quatd_rotate_vec3(inv_q, vec3d_sub(cam_pos_m, v->pos_m));
        Vec3d u_loc       = quatd_rotate_vec3(inv_q, planet_up_w);

        SimCraftPush cpc = {0};
        memcpy(cpc.mvp, mvp.m, sizeof(cpc.mvp));
        cpc.light_dir[0] = (float)l_loc.x;
        cpc.light_dir[1] = (float)l_loc.y;
        cpc.light_dir[2] = (float)l_loc.z;
        cpc.light_dir[3] = (float)v->engine_heat;
        cpc.cam_pos[0]   = (float)c_loc.x;
        cpc.cam_pos[1]   = (float)c_loc.y;
        cpc.cam_pos[2]   = (float)c_loc.z;
        float rh_clamped = sim_clampf((float)v->reentry_heat, 0.0f, 1.0f);
        float sc_clamped = sim_clampf((float)v->heat_scorch, 0.0f, 1.0f);
        cpc.cam_pos[3]   = -rh_clamped; /* Mode <= 0: craft (-reentryHeat in [0..1]) */
        cpc.up_dir[0]    = (float)u_loc.x;
        cpc.up_dir[1]    = (float)u_loc.y;
        cpc.up_dir[2]    = (float)u_loc.z;
        cpc.up_dir[3]    = sim_clampf((float)v->atmo_pressure_atm, 0.0f, 1.0f);
        cpc.fx_params[0] = time_s;
        /* Encode shadowEnable (>= 0.5) + heatScorch [0..1] in fx_params[1] without growing push constants */
        cpc.fx_params[1] = (is_act && run_shadows) ? (1.0f + sc_clamped) : (-sc_clamped);
        cpc.fx_params[2] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
        cpc.fx_params[3] = 0.0016f;

        vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimCraftPush), &cpc);
        if (is_act) {
            cvk_draw_active_buf(c, cmd, f);
        } else {
            cvk_draw_mesh(cmd, &slot->mesh);
        }
    }
}

bool craft_vk_sync_terrain_vel(CraftVk *c,
                               uint32_t frame_idx,
                               const SimSolarSystem *sys,
                               int32_t body_idx,
                               Vec3d focus_pos_m,
                               double focus_alt_m,
                               Vec3d focus_surf_vel_mps,
                               Vec3d sun_pos_m,
                               SimJobSystem *jobs) {
    if (!c || !sys) return true;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;

    if (body_idx < 0 || body_idx >= SIM_BODY_COUNT ||
        sys->bodies[body_idx].surface_type == SIM_SURF_STAR) {
        c->terrain_index_count[f] = 0;
        return true;
    }
    double max_alt_m = sim_terrain_max_active_alt(sys->bodies[body_idx].radius_m);
    if (focus_alt_m >= max_alt_m) {
        c->terrain_index_count[f] = 0;
        if (focus_alt_m >= max_alt_m + 4000.0) {
            sim_terrain_patch_reset(&c->terrain_patch);
        }
        return true;
    }

    const SimCelestialBody *b = &sys->bodies[body_idx];
    Vec3d rel_w = vec3d_sub(focus_pos_m, b->pos_m);
    if (vec3d_len(rel_w) < 1.0) {
        c->terrain_index_count[f] = 0;
        return true;
    }
    Vec3d up_w   = vec3d_norm(rel_w);
    Vec3d up_loc = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), up_w);
    double alt_eff = fmax(focus_alt_m, 1.0);

    if (sim_terrain_needs_rebuild(&c->terrain_patch, body_idx, up_loc, b->radius_m, alt_eff) ||
        c->terrain_scratch.index_count == 0) {
        Vec3d sun_dir_w   = vec3d_norm(vec3d_sub(sun_pos_m, focus_pos_m));
        Vec3d sun_dir_loc = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), sun_dir_w);
        if (!sim_terrain_build_patch_vel(&c->terrain_patch, body_idx, b, up_loc, alt_eff,
                                         focus_surf_vel_mps, sun_dir_loc, jobs, &c->terrain_scratch)) {
            return false;
        }
        c->terrain_sync_dirty_mask = (1U << CRAFT_VK_FRAMES) - 1U;
    }

    if ((c->terrain_sync_dirty_mask & (1U << f)) != 0 && c->terrain_scratch.index_count > 0) {
        uint32_t vc = c->terrain_scratch.vertex_count;
        uint32_t ic = c->terrain_scratch.index_count;
        if (vc > SIM_TERRAIN_MAX_VERTS)   vc = SIM_TERRAIN_MAX_VERTS;
        if (ic > SIM_TERRAIN_MAX_INDICES) ic = SIM_TERRAIN_MAX_INDICES;
        if (!cvk_update_buf(c->device, &c->terrain_vb[f], c->terrain_scratch.vertices,
                            (VkDeviceSize)vc * sizeof(SimTerrainVertex)) ||
            !cvk_update_buf(c->device, &c->terrain_ib[f], c->terrain_scratch.indices,
                            (VkDeviceSize)ic * sizeof(uint32_t))) {
            return false;
        }
        c->terrain_index_count[f] = ic;
        c->terrain_sync_dirty_mask &= ~(1U << f);
    }
    return true;
}

bool craft_vk_sync_terrain(CraftVk *c,
                           uint32_t frame_idx,
                           const SimSolarSystem *sys,
                           int32_t body_idx,
                           Vec3d focus_pos_m,
                           double focus_alt_m,
                           SimJobSystem *jobs) {
    Vec3d sun_p = (sys) ? sys->bodies[SIM_BODY_SUN].pos_m : vec3d_make(0.0, 0.0, 0.0);
    return craft_vk_sync_terrain_vel(c, frame_idx, sys, body_idx, focus_pos_m, focus_alt_m,
                                     vec3d_make(0.0, 0.0, 0.0), sun_p, jobs);
}

void craft_vk_draw_terrain(const CraftVk *c,
                           VkCommandBuffer cmd,
                           uint32_t frame_idx,
                           const SimSolarSystem *sys,
                           Vec3d cam_pos_m,
                           const Mat4f *vp_local,
                           Vec3d sun_pos_m,
                           float time_s) {
    if (!c || !sys || !vp_local || !c->terrain_patch.valid) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    if (c->terrain_index_count[f] == 0) return;

    int32_t bidx = c->terrain_patch.body_idx;
    if (bidx < 0 || bidx >= SIM_BODY_COUNT) return;
    const SimCelestialBody *b = &sys->bodies[bidx];

    Vec3d anchor_pos_m, up_w;
    Quatd q_patch;
    sim_terrain_patch_basis(b, c->terrain_patch.anchor_dir_local, &anchor_pos_m, &q_patch, &up_w);

    Vec3d rel = vec3d_sub(anchor_pos_m, cam_pos_m);
    Mat4f model = mat4f_mul(
        mat4f_translate((float)rel.x, (float)rel.y, (float)rel.z),
        sim_mat4f_from_quatd(q_patch));
    Mat4f mvp = mat4f_mul(*vp_local, model);

    Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sun_pos_m, anchor_pos_m));
    Quatd inv_q     = sim_quatd_conj(q_patch);
    Vec3d l_loc     = quatd_rotate_vec3(inv_q, sun_dir_w);
    Vec3d c_loc     = quatd_rotate_vec3(inv_q, vec3d_sub(cam_pos_m, anchor_pos_m));

    double cam_alt = fmax(vec3d_len(vec3d_sub(cam_pos_m, b->pos_m)) - b->radius_m, 0.0);
    double rho = 0.0, patm = 0.0;
    sim_sample_atmosphere(bidx, cam_alt, &rho, &patm);

    SimCraftPush cpc = {0};
    memcpy(cpc.mvp, mvp.m, sizeof(cpc.mvp));
    float atmo_vis = 0.0f;
    if (b->surface_type == SIM_SURF_MARS_LIKE) {
        atmo_vis = sim_clampf((float)(patm / 0.006) * 0.50f, 0.0f, 0.55f);
    } else if (b->surface_type == SIM_SURF_VENUS_CLOUD) {
        atmo_vis = sim_clampf((float)(patm / 18.0), 0.0f, 1.0f);
    } else if (b->atmo_height_m > 100.0) {
        atmo_vis = sim_clampf((float)patm, 0.0f, 1.0f);
    }

    cpc.light_dir[0] = (float)l_loc.x;
    cpc.light_dir[1] = (float)l_loc.y;
    cpc.light_dir[2] = (float)l_loc.z;
    cpc.light_dir[3] = (float)bidx;
    cpc.cam_pos[0]   = (float)c_loc.x;
    cpc.cam_pos[1]   = (float)c_loc.y;
    cpc.cam_pos[2]   = (float)c_loc.z;
    /* Dedicated terrain_pipeline: terrain.frag decodes surfType = floor(camPos.w - 1.5) */
    cpc.cam_pos[3]   = 2.0f + (float)b->surface_type;
    cpc.up_dir[0]    = 0.0f;
    cpc.up_dir[1]    = 1.0f;
    cpc.up_dir[2]    = 0.0f;
    cpc.up_dir[3]    = atmo_vis;
    float max_alt_f = (float)sim_terrain_max_active_alt(b->radius_m);
    float alt_fade = 1.0f - sim_smoothstepf(max_alt_f * 0.50f, max_alt_f * 0.98f, (float)cam_alt);
    if (alt_fade <= 0.005f) return;

    cpc.fx_params[0] = time_s;
    cpc.fx_params[1] = alt_fade; /* Smooth orbital altitude dissolve [0..1] */
    cpc.fx_params[2] = (float)cam_alt;
    cpc.fx_params[3] = 0.0022f;

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->terrain_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                            0, 1, &c->desc_sets[f], 0, NULL);
    vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimCraftPush), &cpc);

    VkDeviceSize off = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &c->terrain_vb[f].buffer, &off);
    vkCmdBindIndexBuffer(cmd, c->terrain_ib[f].buffer, 0, VK_INDEX_TYPE_UINT32);
    vkCmdDrawIndexed(cmd, c->terrain_index_count[f], 1, 0, 0, 0);
}

bool craft_vk_sync_scatter(CraftVk *c,
                           uint32_t frame_idx,
                           const SimWorld *world,
                           int32_t body_idx,
                           Vec3d focus_pos_m,
                           double focus_alt_m) {
    if (!c || !world) return true;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;

    sim_scatter_record_rover_tracks(&c->scatter_state, world);

    if (!c->terrain_patch.valid || c->terrain_patch.body_idx != body_idx ||
        body_idx < 0 || body_idx >= SIM_BODY_COUNT ||
        focus_alt_m >= SIM_SCATTER_MAX_ALT_M ||
        !sim_body_is_solid(world->solar.bodies[body_idx].surface_type)) {
        c->scatter_index_count[f] = 0;
        return true;
    }

    const SimCelestialBody *b = &world->solar.bodies[body_idx];
    Vec3d rel_w = vec3d_sub(focus_pos_m, b->pos_m);
    if (vec3d_len(rel_w) < 100.0) {
        c->scatter_index_count[f] = 0;
        return true;
    }
    Vec3d focus_dir_loc = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), vec3d_norm(rel_w));

    if (sim_scatter_needs_rebuild(&c->scatter_state, body_idx, focus_dir_loc,
                                  c->terrain_patch.anchor_dir_local, b->radius_m,
                                  c->scatter_built_track_ver)) {
        if (!sim_scatter_build_mesh(&c->scatter_state, body_idx, b, focus_dir_loc,
                                    c->terrain_patch.anchor_dir_local, &c->scatter_scratch)) {
            c->scatter_index_count[f] = 0;
            return true;
        }
        c->scatter_built_track_ver = c->scatter_state.track_version;
        c->scatter_sync_dirty_mask = (1U << CRAFT_VK_FRAMES) - 1U;
    }

    if ((c->scatter_sync_dirty_mask & (1U << f)) != 0) {
        uint32_t vc = c->scatter_scratch.vertex_count;
        uint32_t ic = c->scatter_scratch.index_count;
        if (vc > SIM_SCATTER_MAX_VERTS)   vc = SIM_SCATTER_MAX_VERTS;
        if (ic > SIM_SCATTER_MAX_INDICES) ic = SIM_SCATTER_MAX_INDICES;
        if (vc > 0 && ic > 0) {
            if (!cvk_update_buf(c->device, &c->scatter_vb[f], c->scatter_scratch.vertices,
                                (VkDeviceSize)vc * sizeof(SimCraftVertex)) ||
                !cvk_update_buf(c->device, &c->scatter_ib[f], c->scatter_scratch.indices,
                                (VkDeviceSize)ic * sizeof(uint32_t))) {
                return false;
            }
            c->scatter_index_count[f] = ic;
        } else {
            c->scatter_index_count[f] = 0;
        }
        c->scatter_sync_dirty_mask &= ~(1U << f);
    }
    return true;
}

void craft_vk_draw_scatter(const CraftVk *c,
                           VkCommandBuffer cmd,
                           uint32_t frame_idx,
                           const SimSolarSystem *sys,
                           Vec3d cam_pos_m,
                           const Mat4f *vp_local,
                           Vec3d sun_pos_m,
                           bool run_shadows,
                           float time_s) {
    if (!c || !sys || !vp_local || !c->terrain_patch.valid) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    if (c->scatter_index_count[f] == 0) return;

    int32_t bidx = c->terrain_patch.body_idx;
    if (bidx < 0 || bidx >= SIM_BODY_COUNT) return;
    const SimCelestialBody *b = &sys->bodies[bidx];

    Vec3d anchor_pos_m, up_w;
    Quatd q_patch;
    sim_terrain_patch_basis(b, c->terrain_patch.anchor_dir_local, &anchor_pos_m, &q_patch, &up_w);

    Vec3d rel = vec3d_sub(anchor_pos_m, cam_pos_m);
    Mat4f model = mat4f_mul(
        mat4f_translate((float)rel.x, (float)rel.y, (float)rel.z),
        sim_mat4f_from_quatd(q_patch));
    Mat4f mvp = mat4f_mul(*vp_local, model);

    Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sun_pos_m, anchor_pos_m));
    Quatd inv_q     = sim_quatd_conj(q_patch);
    Vec3d l_loc     = quatd_rotate_vec3(inv_q, sun_dir_w);
    Vec3d c_loc     = quatd_rotate_vec3(inv_q, vec3d_sub(cam_pos_m, anchor_pos_m));

    double cam_alt = fmax(vec3d_len(vec3d_sub(cam_pos_m, b->pos_m)) - b->radius_m, 0.0);
    double rho = 0.0, patm = 0.0;
    sim_sample_atmosphere(bidx, cam_alt, &rho, &patm);
    float atmo_vis = 0.0f;
    if (b->surface_type == SIM_SURF_MARS_LIKE)       atmo_vis = sim_clampf((float)(patm / 0.006) * 0.50f, 0.0f, 0.55f);
    else if (b->surface_type == SIM_SURF_VENUS_CLOUD) atmo_vis = sim_clampf((float)(patm / 18.0), 0.0f, 1.0f);
    else if (b->atmo_height_m > 100.0)               atmo_vis = sim_clampf((float)patm, 0.0f, 1.0f);

    SimCraftPush cpc = {0};
    memcpy(cpc.mvp, mvp.m, sizeof(cpc.mvp));
    cpc.light_dir[0] = (float)l_loc.x; cpc.light_dir[1] = (float)l_loc.y; cpc.light_dir[2] = (float)l_loc.z;
    cpc.light_dir[3] = 0.35f;
    cpc.cam_pos[0]   = (float)c_loc.x; cpc.cam_pos[1]   = (float)c_loc.y; cpc.cam_pos[2]   = (float)c_loc.z;
    cpc.cam_pos[3]   = 2.0f + (float)b->surface_type;
    cpc.up_dir[0]    = 0.0f; cpc.up_dir[1] = 1.0f; cpc.up_dir[2] = 0.0f;
    cpc.up_dir[3]    = atmo_vis;
    cpc.fx_params[0] = time_s;
    cpc.fx_params[1] = run_shadows ? 1.0f : 0.0f;
    cpc.fx_params[2] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
    cpc.fx_params[3] = 0.0018f;

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                            0, 1, &c->desc_sets[f], 0, NULL);
    vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimCraftPush), &cpc);

    VkDeviceSize off = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &c->scatter_vb[f].buffer, &off);
    vkCmdBindIndexBuffer(cmd, c->scatter_ib[f].buffer, 0, VK_INDEX_TYPE_UINT32);
    vkCmdDrawIndexed(cmd, c->scatter_index_count[f], 1, 0, 0, 0);
}

void craft_vk_draw_craters(const CraftVk *c,
                           VkCommandBuffer cmd,
                           uint32_t frame_idx,
                           const SimWorld *world,
                           Vec3d cam_pos_m,
                           const Mat4f *vp_local,
                           Vec3d sun_pos_m,
                           float time_s) {
    if (!c || !world || !vp_local || c->crater_mesh.index_count == 0 || world->site_count == 0) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    bool bound = false;

    uint32_t lim = (world->site_count < SIM_WORLD_MAX_SITES) ? world->site_count : SIM_WORLD_MAX_SITES;
    for (uint32_t i = 0; i < lim; ++i) {
        const SimSurfaceSite *s = &world->sites[i];
        if (!s->active || !s->is_crater) continue;
        if (s->body_idx < 0 || s->body_idx >= SIM_BODY_COUNT) continue;

        const SimCelestialBody *b = &world->solar.bodies[s->body_idx];
        double cl = cos(s->lat_rad);
        Vec3d n_loc = vec3d_make(cl * sin(s->lon_rad),
                                 sin(s->lat_rad),
                                 cl * cos(s->lon_rad));
        /* Seat recessed 3D crater flush with pre-carve bedrock elevation & local slope normal */
        double base_h = sim_terrain_height_dir_base_m(s->body_idx, b->surface_type, b->radius_m, n_loc);
        Vec3d up_w = quatd_rotate_vec3(b->rot_quat, n_loc);
        /* Seat crater rim flush with bedrock (-0.08m sink prevents any floating edge on slopes!) */
        Vec3d site_pos_m = vec3d_add(b->pos_m, vec3d_scale(up_w, b->radius_m + base_h - 0.08));
        Vec3d rel = vec3d_sub(site_pos_m, cam_pos_m);
        if (vec3d_dot(rel, rel) > 28000.0 * 28000.0) continue;

        /* Align crater plane to host terrain slope so craters on crater walls/hills sit flush! */
        Vec3d slope_n = sim_rb_terrain_normal_world(s->body_idx, b, n_loc, base_h);
        Vec3d pole = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
        Vec3d east = vec3d_cross(pole, slope_n);
        if (vec3d_len(east) < 1.0e-5) east = vec3d_make(1.0, 0.0, 0.0);
        else east = vec3d_norm(east);
        Vec3d north = vec3d_norm(vec3d_cross(slope_n, east));
        Quatd q_site = sim_quatd_from_basis(north, slope_n, east);

        float rad = (s->radius_m > 3.0f) ? s->radius_m : 16.0f;
        float hy  = (s->depth_m > 0.4f)  ? s->depth_m  : fminf(rad * 0.22f, 12.0f);
        Mat4f model = mat4f_mul(
            mat4f_mul(mat4f_translate((float)rel.x, (float)rel.y, (float)rel.z),
                      sim_mat4f_from_quatd(q_site)),
            mat4f_scale(rad, hy, rad));
        Mat4f mvp = mat4f_mul(*vp_local, model);

        Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sun_pos_m, site_pos_m));
        Quatd inv_q = sim_quatd_conj(q_site);
        Vec3d l_loc = quatd_rotate_vec3(inv_q, sun_dir_w);
        Vec3d c_loc = quatd_rotate_vec3(inv_q, vec3d_sub(cam_pos_m, site_pos_m));
        double age_s = fmax(0.0, world->solar.sim_time_s - s->ut_s);
        float ember = (float)exp(-age_s / 24.0);
        if (b->surface_type == SIM_SURF_VOLCANIC_IO) ember = fmaxf(ember, 0.82f);
        if (b->surface_type == SIM_SURF_VENUS_CLOUD) ember = fmaxf(ember, 0.35f);
        if (b->surface_type == SIM_SURF_ICE_EUROPA)  ember *= 0.12f;

        double rho = 0.0, patm = 0.0;
        sim_sample_atmosphere(s->body_idx, 0.0, &rho, &patm);
        float atmo_vis = (b->surface_type == SIM_SURF_MARS_LIKE) ? sim_clampf((float)(patm / 0.006) * 0.50f, 0.0f, 0.55f)
                       : ((b->atmo_height_m > 100.0) ? sim_clampf((float)patm, 0.0f, 1.0f) : 0.0f);

        SimCraftPush cpc = {0};
        memcpy(cpc.mvp, mvp.m, sizeof(cpc.mvp));
        cpc.light_dir[0] = (float)l_loc.x;
        cpc.light_dir[1] = (float)l_loc.y;
        cpc.light_dir[2] = (float)l_loc.z;
        cpc.light_dir[3] = ember;
        cpc.cam_pos[0]   = (float)c_loc.x / rad;
        cpc.cam_pos[1]   = (float)c_loc.y / fmaxf(hy, 0.5f);
        cpc.cam_pos[2]   = (float)c_loc.z / rad;
        /* Mode >= 2.0: planetary-geology impact crater & rim boulders (surfType = floor(camPos.w - 1.5)) */
        cpc.cam_pos[3]   = 2.0f + (float)b->surface_type;
        cpc.up_dir[0]    = 0.0f; cpc.up_dir[1] = 1.0f; cpc.up_dir[2] = 0.0f;
        cpc.up_dir[3]    = atmo_vis;
        cpc.fx_params[0] = time_s;
        cpc.fx_params[1] = 0.0f;
        cpc.fx_params[2] = (float)s->body_idx;
        cpc.fx_params[3] = 0.0016f;

        if (!bound) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                                    0, 1, &c->desc_sets[f], 0, NULL);
            bound = true;
        }
        vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimCraftPush), &cpc);
        cvk_draw_mesh(cmd, &c->crater_mesh);
    }
}

bool craft_vk_find_explosion_flash(const SimWorld *world,
                                   Vec3d cam_pos_m,
                                   Vec3d *out_world_pos_m,
                                   float *out_intensity,
                                   float *out_radius_m) {
    if (!world || !out_world_pos_m || !out_intensity || !out_radius_m) return false;
    double best_score = 0.0;
    Vec3d best_pos = vec3d_make(0.0, 0.0, 0.0);
    float best_int = 0.0f;
    float best_rad = 0.0f;

    for (uint32_t i = 0; i < SIM_WORLD_MAX_PARTICLES; ++i) {
        const SimParticle *p = &world->particles[i];
        if (!p->active || p->kind != SIM_PARTICLE_REENTRY_PLASMA) continue;
        /* Only true large explosion fireball cores (size >= 3.2 m and early bright flash) */
        if (p->size_m < 3.2f || p->age_s > 0.65f) continue;
        if (p->soi_body < 0 || p->soi_body >= SIM_BODY_COUNT) continue;

        Vec3d wp = vec3d_add(world->solar.bodies[p->soi_body].pos_m, p->rel_pos_m);
        Vec3d rel = vec3d_sub(wp, cam_pos_m);
        double d2 = vec3d_dot(rel, rel);
        if (d2 < 1.0 || d2 > 22000.0 * 22000.0) continue;

        float life = sim_clampf(1.0f - (p->age_s / fmaxf(p->max_age_s, 0.10f)), 0.0f, 1.0f);
        float inten = life * life * p->color[3];
        double score = (double)inten * (double)p->size_m;
        if (score > best_score) {
            best_score = score;
            best_pos = wp;
            best_int = inten;
            best_rad = p->size_m;
        }
    }

    if (best_score <= 0.05) return false;
    *out_world_pos_m = best_pos;
    *out_intensity   = sim_clampf(best_int * 1.15f, 0.0f, 1.25f);
    *out_radius_m    = best_rad;
    return true;
}

void craft_vk_draw_particles(const CraftVk *c,
                             VkCommandBuffer cmd,
                             uint32_t frame_idx,
                             const Mat4f *vp_local) {
    if (!c || !vp_local || !c->particle_pipeline) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;
    if (c->particle_vert_count[f] == 0) return;

    SimUnlitPush upc = {0};
    memcpy(upc.mvp, vp_local->m, sizeof(upc.mvp));
    upc.light_dir[0] = c->smoke_sun_view[0];
    upc.light_dir[1] = c->smoke_sun_view[1];
    upc.light_dir[2] = c->smoke_sun_view[2];
    upc.light_dir[3] = c->smoke_sun_view[3];
    upc.tint[0] = 1.0f; upc.tint[1] = 1.0f; upc.tint[2] = 1.0f;

    VkDeviceSize off = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &c->particle_vb[f].buffer, &off);

    uint32_t smoke_n = c->particle_smoke_count[f];
    uint32_t glow_n  = (c->particle_vert_count[f] > smoke_n) ? (c->particle_vert_count[f] - smoke_n) : 0U;

    /* 1. Volumetric 3D-lit smoke, launch steam, SRB trails & planetary dust (tint.a = -1.0) */
    if (smoke_n > 0 && c->smoke_pipeline) {
        upc.tint[3] = -1.0f;
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->smoke_pipeline);
        vkCmdPushConstants(cmd, c->particle_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        vkCmdDraw(cmd, smoke_n, 1, 0, 0);
    }

    /* 2. Incandescent fireballs, sparks, reentry plasma & glowing RCS jets (tint.a = -2.0) */
    if (glow_n > 0) {
        upc.tint[3] = -2.0f;
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->particle_pipeline);
        vkCmdPushConstants(cmd, c->particle_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        vkCmdDraw(cmd, glow_n, 1, smoke_n, 0);
    }
}


bool craft_vk_sync_iva(CraftVk *c, uint32_t frame_idx, const SimIvaState *iva) {
    if (!c || !iva) return true;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;

    /* 1. Static Orion Pressure Vessel + Hatch + 4 Windows + Seats + Honeywell Housings:
     *    Uploaded ONCE lazily (zero per-frame memcpy of ~23.5K static vertices -> 60 FPS V3D!) */
    if (iva->static_mesh_built &&
        iva->static_mesh.vertex_count > 0 &&
        iva->static_mesh.index_count > 0 &&
        iva->static_mesh_version != c->iva_static_version) {
        if (c->iva_static_mesh.index_count > 0) {
            vkDeviceWaitIdle(c->device);
            cvk_destroy_mesh(c->device, &c->iva_static_mesh);
        }
        if (!cvk_upload_mesh(c, &iva->static_mesh, &c->iva_static_mesh)) {
            return false;
        }
        c->iva_static_version = iva->static_mesh_version;
    }

    /* 2. Lightweight Double-Buffered Dynamic Controls (64 switches, 60 bezel buttons, STAGE guard, THC/RHC) */
    const SimCraftMesh *dyn = (iva->dynamic_mesh.index_count > 0) ? &iva->dynamic_mesh : &iva->pbr_mesh;
    uint32_t vc = dyn->vertex_count;
    uint32_t ic = dyn->index_count;
    if (vc > CRAFT_IVA_MAX_VERTS)   vc = CRAFT_IVA_MAX_VERTS;
    if (ic > CRAFT_IVA_MAX_INDICES) ic = CRAFT_IVA_MAX_INDICES;
    if (vc > 0 && ic > 0 && dyn->vertices && dyn->indices) {
        if (!cvk_update_buf(c->device, &c->iva_vb[f], dyn->vertices,
                            (VkDeviceSize)vc * sizeof(SimCraftVertex)) ||
            !cvk_update_buf(c->device, &c->iva_ib[f], dyn->indices,
                            (VkDeviceSize)ic * sizeof(uint32_t))) {
            return false;
        }
        c->iva_index_count[f] = ic;
    } else {
        c->iva_index_count[f] = 0;
    }

    /* 3. Emissive 3D Layer (3 DU LCD planes, 6 Caution/Warning lamps, LEDs, floodlights, window glare) */
    uint32_t etc = iva->emissive_tri_count;
    if (etc > SIM_IVA_MAX_EMISSIVE_VERTS) etc = SIM_IVA_MAX_EMISSIVE_VERTS;
    if (etc > 0 && iva->emissive_tri_verts) {
        if (!cvk_update_buf(c->device, &c->iva_emissive_tri_vb[f], iva->emissive_tri_verts,
                            (VkDeviceSize)etc * sizeof(SimVertex))) {
            return false;
        }
        c->iva_emissive_tri_count[f] = etc;
    } else {
        c->iva_emissive_tri_count[f] = 0;
    }

    uint32_t elc = iva->emissive_line_count;
    if (elc > SIM_IVA_MAX_EMISSIVE_LINES) elc = SIM_IVA_MAX_EMISSIVE_LINES;
    if (elc > 0 && iva->emissive_line_verts) {
        if (!cvk_update_buf(c->device, &c->iva_emissive_line_vb[f], iva->emissive_line_verts,
                            (VkDeviceSize)elc * sizeof(SimVertex))) {
            return false;
        }
        c->iva_emissive_line_count[f] = elc;
    } else {
        c->iva_emissive_line_count[f] = 0;
    }
    return true;
}

void craft_vk_draw_iva(const CraftVk *c,
                       VkCommandBuffer cmd,
                       uint32_t frame_idx,
                       const SimIvaState *iva,
                       const SimWorld *world,
                       Vec3d sun_pos_m,
                       const Mat4f *vp_cockpit,
                       VkPipeline unlit_solid_pipe,
                       VkPipeline unlit_lines_pipe,
                       VkPipelineLayout unlit_pipe_layout,
                       float time_s) {
    if (!c || !iva || !vp_cockpit) return;
    uint32_t f = frame_idx % CRAFT_VK_FRAMES;

    bool has_static = (c->iva_static_mesh.index_count > 0);
    bool has_dyn    = (c->iva_index_count[f] > 0);

    /* 1. Single PBR Pipeline Bind -> Draw Static Orion Cabin VBO + Dynamic Animated Controls VBO */
    if ((has_static || has_dyn) && c->pbr_pipeline) {
        float fl_lvl = (iva->floodlights[0].enabled) ? iva->floodlights[0].intensity : 0.0f;
        Vec3d light_cockpit = vec3d_norm(vec3d_make(0.28, 0.74, 0.60));
        const SimWorldEntity *act = world ? sim_world_active_const(world) : NULL;
        if (act) {
            Vec3d sun_w = vec3d_norm(vec3d_sub(sun_pos_m, act->vessel.pos_m));
            Vec3d c_right = quatd_rotate_vec3(act->vessel.att, vec3d_make(1.0, 0.0, 0.0));
            Vec3d c_up    = quatd_rotate_vec3(act->vessel.att, vec3d_make(0.0, 0.0, 1.0));
            Vec3d c_fwd   = quatd_rotate_vec3(act->vessel.att, vec3d_make(0.0, 1.0, 0.0));
            Vec3d sun_c   = vec3d_make(vec3d_dot(sun_w, c_right),
                                       vec3d_dot(sun_w, c_up),
                                      -vec3d_dot(sun_w, c_fwd));
            /* Blend real external sunlight sweeping through Orion's 4 windows with cabin LED floodlights */
            Vec3d dome = vec3d_make(0.0, 0.86, 0.50);
            double dome_w = 0.20 + 0.55 * (double)fl_lvl;
            light_cockpit = vec3d_norm(vec3d_add(vec3d_scale(sun_c, 1.0 - dome_w * 0.5),
                                                 vec3d_scale(dome, dome_w)));
        }

        SimCraftPush cpc = {0};
        memcpy(cpc.mvp, vp_cockpit->m, sizeof(cpc.mvp));
        cpc.light_dir[0] = (float)light_cockpit.x;
        cpc.light_dir[1] = (float)light_cockpit.y;
        cpc.light_dir[2] = (float)light_cockpit.z;
        cpc.light_dir[3] = 0.0f; /* Zero engine nozzle glow inside cockpit */
        cpc.cam_pos[0]   = iva->eye_local.x;
        cpc.cam_pos[1]   = iva->eye_local.y;
        cpc.cam_pos[2]   = iva->eye_local.z;
        cpc.cam_pos[3]   = 0.0f; /* Craft PBR mode with zero reentry plasma/wobble */
        cpc.up_dir[0]    = 0.0f;
        cpc.up_dir[1]    = 1.0f;
        cpc.up_dir[2]    = 0.0f;
        cpc.up_dir[3]    = 0.18f + 0.74f * fl_lvl; /* Driven directly by CABIN LIGHTS + FLD LVL rotary */
        cpc.fx_params[0] = time_s;
        cpc.fx_params[1] = 0.0f; /* Shadows disabled in IVA for 60 FPS on RPi 5 V3D */
        cpc.fx_params[2] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
        cpc.fx_params[3] = 0.0016f;

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipeline);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, c->pbr_pipe_layout,
                                0, 1, &c->desc_sets[f], 0, NULL);
        vkCmdPushConstants(cmd, c->pbr_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimCraftPush), &cpc);

        if (has_static) {
            cvk_draw_mesh(cmd, &c->iva_static_mesh);
        }
        if (has_dyn) {
            VkDeviceSize off = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &c->iva_vb[f].buffer, &off);
            vkCmdBindIndexBuffer(cmd, c->iva_ib[f].buffer, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, c->iva_index_count[f], 1, 0, 0, 0);
        }
    }

    /* 2. Draw Emissive 3D Layer (3 DU LCD planes, 6 Caution/Warning lamps, LEDs, floodlights -> subtle HDR bloom!) */
    SimUnlitPush upc = {0};
    memcpy(upc.mvp, vp_cockpit->m, sizeof(upc.mvp));
    upc.tint[0] = 1.38f; upc.tint[1] = 1.38f; upc.tint[2] = 1.42f; upc.tint[3] = 1.0f;

    if (c->iva_emissive_tri_count[f] > 0 && unlit_solid_pipe && unlit_pipe_layout) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, unlit_solid_pipe);
        vkCmdPushConstants(cmd, unlit_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        VkDeviceSize off = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &c->iva_emissive_tri_vb[f].buffer, &off);
        vkCmdDraw(cmd, c->iva_emissive_tri_count[f], 1, 0, 0);
    }

    if (c->iva_emissive_line_count[f] > 0 && unlit_lines_pipe && unlit_pipe_layout) {
        upc.tint[0] = 1.55f; upc.tint[1] = 1.55f; upc.tint[2] = 1.62f; upc.tint[3] = 1.0f;
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, unlit_lines_pipe);
        vkCmdPushConstants(cmd, unlit_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        VkDeviceSize off = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &c->iva_emissive_line_vb[f].buffer, &off);
        vkCmdDraw(cmd, c->iva_emissive_line_count[f], 1, 0, 0);
    }
}

void craft_vk_shutdown(CraftVk *c) {
    if (!c) return;
    sim_craft_mesh_free(&c->active_scratch);
    sim_terrain_mesh_free(&c->terrain_scratch);
    sim_terrain_patch_free(&c->terrain_patch);
    sim_craft_mesh_free(&c->scatter_scratch);
    free(c->particle_scratch);
    c->particle_scratch = NULL;

    if (!c->device) return;
    vkDeviceWaitIdle(c->device);

    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        cvk_destroy_mesh(c->device, &c->entity_slots[i].mesh);
    }
    cvk_destroy_mesh(c->device, &c->vessel_mesh);
    cvk_destroy_mesh(c->device, &c->pad_mesh);
    cvk_destroy_mesh(c->device, &c->hangar_mesh);
    cvk_destroy_mesh(c->device, &c->crater_mesh);
    cvk_destroy_mesh(c->device, &c->iva_static_mesh);

    for (uint32_t f = 0; f < CRAFT_VK_FRAMES; ++f) {
        cvk_destroy_buf(c->device, &c->shadow_ubo[f]);
        cvk_destroy_buf(c->device, &c->active_vb[f]);
        cvk_destroy_buf(c->device, &c->active_ib[f]);
        cvk_destroy_buf(c->device, &c->particle_vb[f]);
        cvk_destroy_buf(c->device, &c->terrain_vb[f]);
        cvk_destroy_buf(c->device, &c->terrain_ib[f]);
        cvk_destroy_buf(c->device, &c->scatter_vb[f]);
        cvk_destroy_buf(c->device, &c->scatter_ib[f]);
        cvk_destroy_buf(c->device, &c->iva_vb[f]);
        cvk_destroy_buf(c->device, &c->iva_ib[f]);
        cvk_destroy_buf(c->device, &c->iva_emissive_tri_vb[f]);
        cvk_destroy_buf(c->device, &c->iva_emissive_line_vb[f]);
    }

    cvk_destroy_tex(c->device, &c->atlas_albedo);
    cvk_destroy_tex(c->device, &c->atlas_normal);
    cvk_destroy_tex(c->device, &c->atlas_orm);
    cvk_destroy_tex(c->device, &c->terrain_detail);
    cvk_destroy_tex(c->device, &c->terrain_macro);
    if (c->atlas_sampler) vkDestroySampler(c->device, c->atlas_sampler, NULL);
    if (c->terrain_detail_sampler) vkDestroySampler(c->device, c->terrain_detail_sampler, NULL);

    if (c->smoke_pipeline) vkDestroyPipeline(c->device, c->smoke_pipeline, NULL);
    if (c->particle_pipeline) vkDestroyPipeline(c->device, c->particle_pipeline, NULL);
    if (c->particle_pipe_layout) vkDestroyPipelineLayout(c->device, c->particle_pipe_layout, NULL);
    if (c->terrain_pipeline) vkDestroyPipeline(c->device, c->terrain_pipeline, NULL);
    if (c->pbr_pipeline) vkDestroyPipeline(c->device, c->pbr_pipeline, NULL);
    if (c->pbr_pipe_layout) vkDestroyPipelineLayout(c->device, c->pbr_pipe_layout, NULL);
    if (c->shadow_pipeline) vkDestroyPipeline(c->device, c->shadow_pipeline, NULL);
    if (c->shadow_pipe_layout) vkDestroyPipelineLayout(c->device, c->shadow_pipe_layout, NULL);

    if (c->desc_pool) vkDestroyDescriptorPool(c->device, c->desc_pool, NULL);
    if (c->desc_layout) vkDestroyDescriptorSetLayout(c->device, c->desc_layout, NULL);

    if (c->shadow_framebuffer) vkDestroyFramebuffer(c->device, c->shadow_framebuffer, NULL);
    if (c->shadow_render_pass) vkDestroyRenderPass(c->device, c->shadow_render_pass, NULL);
    if (c->shadow_sampler) vkDestroySampler(c->device, c->shadow_sampler, NULL);
    if (c->shadow_view) vkDestroyImageView(c->device, c->shadow_view, NULL);
    if (c->shadow_image) vkDestroyImage(c->device, c->shadow_image, NULL);
    if (c->shadow_memory) vkFreeMemory(c->device, c->shadow_memory, NULL);

    memset(c, 0, sizeof(*c));
}
