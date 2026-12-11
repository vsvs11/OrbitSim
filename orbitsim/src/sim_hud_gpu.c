#include "sim_hud_vk.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HVK_CHECK(expr)                                                          \
    do {                                                                         \
        VkResult hvk_r__ = (expr);                                               \
        if (hvk_r__ != VK_SUCCESS) {                                             \
            fprintf(stderr, "[HudVk ERROR] %s failed (%d) at %s:%d\n",           \
                    #expr, (int)hvk_r__, __FILE__, __LINE__);                    \
            return false;                                                        \
        }                                                                        \
    } while (0)

static uint8_t *hvk_read_file(const char *path, size_t *out_sz) {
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

static bool hvk_load_shader(VkDevice dev, const char *shader_dir, const char *name, VkShaderModule *out_mod) {
    const char *prefixes[3] = { shader_dir ? shader_dir : "./shaders", "./shaders", "./build/shaders" };
    char path[512];
    uint8_t *code = NULL;
    size_t sz = 0;
    for (int i = 0; i < 3; ++i) {
        snprintf(path, sizeof(path), "%s/%s", prefixes[i], name);
        code = hvk_read_file(path, &sz);
        if (code) break;
    }
    if (!code) {
        fprintf(stderr, "[HudVk ERROR] Shader not found: %s\n", name);
        return false;
    }
    VkShaderModuleCreateInfo smci = {0};
    smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smci.codeSize = sz;
    smci.pCode = (const uint32_t *)code;
    VkResult res = vkCreateShaderModule(dev, &smci, NULL, out_mod);
    free(code);
    if (res != VK_SUCCESS) {
        fprintf(stderr, "[HudVk ERROR] vkCreateShaderModule(%s) failed (%d)\n", name, (int)res);
        return false;
    }
    return true;
}

static uint32_t hvk_find_mem(VkPhysicalDevice phys, uint32_t filter, VkMemoryPropertyFlags props) {
    VkPhysicalDeviceMemoryProperties mp;
    vkGetPhysicalDeviceMemoryProperties(phys, &mp);
    for (uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
        if ((filter & (1U << i)) && ((mp.memoryTypes[i].propertyFlags & props) == props)) {
            return i;
        }
    }
    return UINT32_MAX;
}

static bool hvk_create_buf(const SimHudVk *h, VkDeviceSize sz, VkBufferUsageFlags usage,
                           VkMemoryPropertyFlags props, const void *data, HudGpuBuf *out) {
    VkBufferCreateInfo bci = {0};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = sz;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    HVK_CHECK(vkCreateBuffer(h->device, &bci, NULL, &out->buffer));

    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(h->device, out->buffer, &req);
    uint32_t mt = hvk_find_mem(h->phys, req.memoryTypeBits, props);
    if (mt == UINT32_MAX) return false;

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    HVK_CHECK(vkAllocateMemory(h->device, &mai, NULL, &out->memory));
    HVK_CHECK(vkBindBufferMemory(h->device, out->buffer, out->memory, 0));
    out->size = sz;

    if (data) {
        void *mapped = NULL;
        HVK_CHECK(vkMapMemory(h->device, out->memory, 0, sz, 0, &mapped));
        memcpy(mapped, data, (size_t)sz);
        vkUnmapMemory(h->device, out->memory);
    }
    return true;
}

static void hvk_destroy_buf(VkDevice dev, HudGpuBuf *b) {
    if (b->buffer) vkDestroyBuffer(dev, b->buffer, NULL);
    if (b->memory) vkFreeMemory(dev, b->memory, NULL);
    memset(b, 0, sizeof(*b));
}

static void hvk_destroy_tex(VkDevice dev, HudGpuTex *t) {
    if (t->view) vkDestroyImageView(dev, t->view, NULL);
    if (t->image) vkDestroyImage(dev, t->image, NULL);
    if (t->memory) vkFreeMemory(dev, t->memory, NULL);
    memset(t, 0, sizeof(*t));
}

static bool hvk_upload_tex(const SimHudVk *h, uint32_t w, uint32_t height,
                           VkFormat fmt, uint32_t bpp, bool gen_mips,
                           const uint8_t *pixels, HudGpuTex *out) {
    VkDeviceSize bytes = (VkDeviceSize)w * (VkDeviceSize)height * (VkDeviceSize)bpp;
    HudGpuBuf staging = {0};
    VkMemoryPropertyFlags hf = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!hvk_create_buf(h, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, hf, pixels, &staging)) {
        return false;
    }

    uint32_t max_dim = (w > height) ? w : height;
    uint32_t mips = 1;
    if (gen_mips && h->mip_blit_ok && max_dim > 1) {
        mips = (uint32_t)floor(log2((double)max_dim)) + 1U;
    }

    VkImageCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = fmt;
    ici.extent.width = w;
    ici.extent.height = height;
    ici.extent.depth = 1;
    ici.mipLevels = mips;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                ((mips > 1) ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0U);
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    if (vkCreateImage(h->device, &ici, NULL, &out->image) != VK_SUCCESS) {
        hvk_destroy_buf(h->device, &staging);
        return false;
    }

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(h->device, out->image, &req);
    uint32_t mt = hvk_find_mem(h->phys, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mt == UINT32_MAX) {
        hvk_destroy_buf(h->device, &staging);
        hvk_destroy_tex(h->device, out);
        return false;
    }

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(h->device, &mai, NULL, &out->memory) != VK_SUCCESS ||
        vkBindImageMemory(h->device, out->image, out->memory, 0) != VK_SUCCESS) {
        hvk_destroy_buf(h->device, &staging);
        hvk_destroy_tex(h->device, out);
        return false;
    }

    VkCommandBufferAllocateInfo cbai = {0};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = h->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    if (vkAllocateCommandBuffers(h->device, &cbai, &cmd) != VK_SUCCESS) {
        hvk_destroy_buf(h->device, &staging);
        hvk_destroy_tex(h->device, out);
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
    region.imageExtent.height = height;
    region.imageExtent.depth = 1;
    vkCmdCopyBufferToImage(cmd, staging.buffer, out->image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

    int32_t mw = (int32_t)w, mh = (int32_t)height;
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
    VkResult sub = vkQueueSubmit(h->graphics_queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(h->graphics_queue);
    vkFreeCommandBuffers(h->device, h->cmd_pool, 1, &cmd);
    hvk_destroy_buf(h->device, &staging);
    if (sub != VK_SUCCESS) { hvk_destroy_tex(h->device, out); return false; }

    out->mip_levels = mips;
    VkImageViewCreateInfo vci = {0};
    vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vci.image = out->image;
    vci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vci.format = fmt;
    vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    vci.subresourceRange.levelCount = mips;
    vci.subresourceRange.layerCount = 1;
    HVK_CHECK(vkCreateImageView(h->device, &vci, NULL, &out->view));
    return true;
}

static bool hvk_create_pipelines(SimHudVk *h, VkRenderPass hud_render_pass, VkRenderPass hdr_render_pass, const char *shader_dir) {
    VkShaderModule hud_vs = VK_NULL_HANDLE, hud_fs = VK_NULL_HANDLE;
    VkShaderModule nb_vs  = VK_NULL_HANDLE, nb_fs  = VK_NULL_HANDLE;
    VkShaderModule bl_vs  = VK_NULL_HANDLE, bl_fs  = VK_NULL_HANDLE;

    bool ok_sh =
        hvk_load_shader(h->device, shader_dir, "hud_gpu.vert.spv", &hud_vs) &&
        hvk_load_shader(h->device, shader_dir, "hud_gpu.frag.spv", &hud_fs) &&
        hvk_load_shader(h->device, shader_dir, "navball.vert.spv", &nb_vs)  &&
        hvk_load_shader(h->device, shader_dir, "navball.frag.spv", &nb_fs)  &&
        hvk_load_shader(h->device, shader_dir, "bloom.vert.spv",   &bl_vs)  &&
        hvk_load_shader(h->device, shader_dir, "bloom.frag.spv",   &bl_fs);
    if (!ok_sh) {
        if (hud_vs) vkDestroyShaderModule(h->device, hud_vs, NULL);
        if (hud_fs) vkDestroyShaderModule(h->device, hud_fs, NULL);
        if (nb_vs)  vkDestroyShaderModule(h->device, nb_vs, NULL);
        if (nb_fs)  vkDestroyShaderModule(h->device, nb_fs, NULL);
        if (bl_vs)  vkDestroyShaderModule(h->device, bl_vs, NULL);
        if (bl_fs)  vkDestroyShaderModule(h->device, bl_fs, NULL);
        return false;
    }

    /* Pipeline layouts (all push constants strictly <= 128 bytes) */
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimHudGpuPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1; plci.pSetLayouts = &h->desc_layout;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(h->device, &plci, NULL, &h->hud_pipe_layout) != VK_SUCCESS) goto fail_sh;
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimNavBallPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1; plci.pSetLayouts = &h->desc_layout;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(h->device, &plci, NULL, &h->navball_pipe_layout) != VK_SUCCESS) goto fail_sh;
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimBloomPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(h->device, &plci, NULL, &h->bloom_pipe_layout) != VK_SUCCESS) goto fail_sh;
    }

    VkPipelineViewportStateCreateInfo vp = {0};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1; vp.scissorCount = 1;

    VkDynamicState dyn_states[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkPipelineDynamicStateCreateInfo dyn = {0};
    dyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dyn.dynamicStateCount = 2; dyn.pDynamicStates = dyn_states;

    VkPipelineMultisampleStateCreateInfo ms = {0};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineInputAssemblyStateCreateInfo ia = {0};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineRasterizationStateCreateInfo rs = {0};
    rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = VK_CULL_MODE_NONE;
    rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    rs.lineWidth = 1.0f;

    VkPipelineDepthStencilStateCreateInfo ds = {0};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = VK_FALSE;
    ds.depthWriteEnable = VK_FALSE;

    VkPipelineColorBlendAttachmentState cb_alpha = {0};
    cb_alpha.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                              VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    cb_alpha.blendEnable = VK_TRUE;
    cb_alpha.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    cb_alpha.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_alpha.colorBlendOp = VK_BLEND_OP_ADD;
    cb_alpha.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_alpha.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_alpha.alphaBlendOp = VK_BLEND_OP_ADD;

    VkPipelineColorBlendAttachmentState cb_add = cb_alpha;
    cb_add.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.dstColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;

    VkPipelineColorBlendStateCreateInfo cb = {0};
    cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    cb.attachmentCount = 1;
    cb.pAttachments = &cb_alpha;

    VkPipelineShaderStageCreateInfo stages[2];
    memset(stages, 0, sizeof(stages));
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].pName = "main";

    VkGraphicsPipelineCreateInfo pci = {0};
    pci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    pci.stageCount = 2;
    pci.pStages = stages;
    pci.pInputAssemblyState = &ia;
    pci.pViewportState = &vp;
    pci.pRasterizationState = &rs;
    pci.pMultisampleState = &ms;
    pci.pDepthStencilState = &ds;
    pci.pColorBlendState = &cb;
    pci.pDynamicState = &dyn;
    pci.renderPass = hud_render_pass;
    pci.subpass = 0;

    /* 1. Single-batch SDF GPU HUD Pipeline */
    VkVertexInputBindingDescription hud_bind = { 0, sizeof(SimHudGpuVertex), VK_VERTEX_INPUT_RATE_VERTEX };
    VkVertexInputAttributeDescription hud_attr[3];
    memset(hud_attr, 0, sizeof(hud_attr));
    hud_attr[0].location = 0; hud_attr[0].format = VK_FORMAT_R32G32_SFLOAT;       hud_attr[0].offset = (uint32_t)offsetof(SimHudGpuVertex, pos);
    hud_attr[1].location = 1; hud_attr[1].format = VK_FORMAT_R32G32_SFLOAT;       hud_attr[1].offset = (uint32_t)offsetof(SimHudGpuVertex, uv);
    hud_attr[2].location = 2; hud_attr[2].format = VK_FORMAT_R32G32B32A32_SFLOAT; hud_attr[2].offset = (uint32_t)offsetof(SimHudGpuVertex, color);
    VkPipelineVertexInputStateCreateInfo hud_vi = {0};
    hud_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    hud_vi.vertexBindingDescriptionCount = 1; hud_vi.pVertexBindingDescriptions = &hud_bind;
    hud_vi.vertexAttributeDescriptionCount = 3; hud_vi.pVertexAttributeDescriptions = hud_attr;

    stages[0].module = hud_vs; stages[1].module = hud_fs;
    pci.pVertexInputState = &hud_vi;
    pci.layout = h->hud_pipe_layout;
    VkResult r0 = vkCreateGraphicsPipelines(h->device, VK_NULL_HANDLE, 1, &pci, NULL, &h->hud_pipeline);

    /* 2. True 3D GPU NavBall Pipeline (convex front hemisphere clipped analytically in frag) */
    VkVertexInputBindingDescription nb_bind = { 0, sizeof(SimNavBallVertex), VK_VERTEX_INPUT_RATE_VERTEX };
    VkVertexInputAttributeDescription nb_attr[3];
    memset(nb_attr, 0, sizeof(nb_attr));
    nb_attr[0].location = 0; nb_attr[0].format = VK_FORMAT_R32G32B32_SFLOAT; nb_attr[0].offset = (uint32_t)offsetof(SimNavBallVertex, pos);
    nb_attr[1].location = 1; nb_attr[1].format = VK_FORMAT_R32G32B32_SFLOAT; nb_attr[1].offset = (uint32_t)offsetof(SimNavBallVertex, normal);
    nb_attr[2].location = 2; nb_attr[2].format = VK_FORMAT_R32G32_SFLOAT;    nb_attr[2].offset = (uint32_t)offsetof(SimNavBallVertex, uv);
    VkPipelineVertexInputStateCreateInfo nb_vi = {0};
    nb_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    nb_vi.vertexBindingDescriptionCount = 1; nb_vi.pVertexBindingDescriptions = &nb_bind;
    nb_vi.vertexAttributeDescriptionCount = 3; nb_vi.pVertexAttributeDescriptions = nb_attr;

    stages[0].module = nb_vs; stages[1].module = nb_fs;
    pci.pVertexInputState = &nb_vi;
    pci.layout = h->navball_pipe_layout;
    VkResult r1 = vkCreateGraphicsPipelines(h->device, VK_NULL_HANDLE, 1, &pci, NULL, &h->navball_pipeline);

    /* 3. Additive Optical Bloom / Lens Flare Pipeline (empty vertex input, 6 verts via gl_VertexIndex) */
    VkPipelineVertexInputStateCreateInfo empty_vi = {0};
    empty_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    stages[0].module = bl_vs; stages[1].module = bl_fs;
    pci.pVertexInputState = &empty_vi;
    pci.renderPass = hdr_render_pass;
    pci.layout = h->bloom_pipe_layout;
    cb.pAttachments = &cb_add;
    VkResult r2 = vkCreateGraphicsPipelines(h->device, VK_NULL_HANDLE, 1, &pci, NULL, &h->bloom_pipeline);

    vkDestroyShaderModule(h->device, hud_vs, NULL);
    vkDestroyShaderModule(h->device, hud_fs, NULL);
    vkDestroyShaderModule(h->device, nb_vs, NULL);
    vkDestroyShaderModule(h->device, nb_fs, NULL);
    vkDestroyShaderModule(h->device, bl_vs, NULL);
    vkDestroyShaderModule(h->device, bl_fs, NULL);
    return (r0 == VK_SUCCESS && r1 == VK_SUCCESS && r2 == VK_SUCCESS);

fail_sh:
    vkDestroyShaderModule(h->device, hud_vs, NULL);
    vkDestroyShaderModule(h->device, hud_fs, NULL);
    vkDestroyShaderModule(h->device, nb_vs, NULL);
    vkDestroyShaderModule(h->device, nb_fs, NULL);
    vkDestroyShaderModule(h->device, bl_vs, NULL);
    vkDestroyShaderModule(h->device, bl_fs, NULL);
    return false;
}

bool sim_hud_vk_init(SimHudVk *h,
                     VkPhysicalDevice phys,
                     VkDevice device,
                     VkQueue graphics_queue,
                     VkCommandPool cmd_pool,
                     VkRenderPass main_render_pass,
                     bool aniso_ok,
                     float max_aniso,
                     bool mip_blit_ok,
                     const char *shader_dir) {
    return sim_hud_vk_init_ex(h, phys, device, graphics_queue, cmd_pool,
                              main_render_pass, main_render_pass,
                              aniso_ok, max_aniso, mip_blit_ok, shader_dir);
}

bool sim_hud_vk_init_ex(SimHudVk *h,
                        VkPhysicalDevice phys,
                        VkDevice device,
                        VkQueue graphics_queue,
                        VkCommandPool cmd_pool,
                        VkRenderPass hud_render_pass,
                        VkRenderPass hdr_render_pass,
                        bool aniso_ok,
                        float max_aniso,
                        bool mip_blit_ok,
                        const char *shader_dir) {
    memset(h, 0, sizeof(*h));
    h->phys = phys;
    h->device = device;
    h->graphics_queue = graphics_queue;
    h->cmd_pool = cmd_pool;
    h->aniso_ok = aniso_ok;
    h->max_aniso = max_aniso;
    h->mip_blit_ok = mip_blit_ok;

    /* 1. Synthesize & upload SDF Font Atlas (R8) + 3D NavBall Texture (RGBA8) */
    SimSdfFontAtlas font = {0};
    SimNavBallTex nb_tex = {0};
    if (!sim_sdf_font_generate(&font) || !sim_navball_generate_texture(&nb_tex, &font)) {
        sim_navball_tex_free(&nb_tex);
        sim_sdf_font_free(&font);
        return false;
    }

    bool ok_tex =
        hvk_upload_tex(h, font.width, font.height, VK_FORMAT_R8_UNORM, 1, false, font.r8, &h->font_tex) &&
        hvk_upload_tex(h, nb_tex.width, nb_tex.height, VK_FORMAT_R8G8B8A8_UNORM, 4, true, nb_tex.rgba, &h->navball_tex);
    sim_navball_tex_free(&nb_tex);
    sim_sdf_font_free(&font);
    if (!ok_tex) return false;

    /* 2. Samplers (guard anisotropy behind feature check) */
    VkSamplerCreateInfo sci = {0};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.anisotropyEnable = VK_FALSE;
    sci.maxAnisotropy = 1.0f;
    sci.minLod = 0.0f;
    sci.maxLod = 1.0f;
    HVK_CHECK(vkCreateSampler(h->device, &sci, NULL, &h->font_sampler));

    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT; /* Equirectangular 0..360 wrap */
    sci.anisotropyEnable = aniso_ok ? VK_TRUE : VK_FALSE;
    sci.maxAnisotropy = aniso_ok ? max_aniso : 1.0f;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    HVK_CHECK(vkCreateSampler(h->device, &sci, NULL, &h->navball_sampler));

    /* 3. Descriptor layout, pool & 2 sets */
    VkDescriptorSetLayoutBinding b = {0};
    b.binding = 0;
    b.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    b.descriptorCount = 1;
    b.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo dlci = {0};
    dlci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dlci.bindingCount = 1;
    dlci.pBindings = &b;
    HVK_CHECK(vkCreateDescriptorSetLayout(h->device, &dlci, NULL, &h->desc_layout));

    VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 };
    VkDescriptorPoolCreateInfo dpci = {0};
    dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpci.maxSets = 2;
    dpci.poolSizeCount = 1;
    dpci.pPoolSizes = &ps;
    HVK_CHECK(vkCreateDescriptorPool(h->device, &dpci, NULL, &h->desc_pool));

    VkDescriptorSetLayout lays[2] = { h->desc_layout, h->desc_layout };
    VkDescriptorSet sets[2] = { VK_NULL_HANDLE, VK_NULL_HANDLE };
    VkDescriptorSetAllocateInfo dsai = {0};
    dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsai.descriptorPool = h->desc_pool;
    dsai.descriptorSetCount = 2;
    dsai.pSetLayouts = lays;
    HVK_CHECK(vkAllocateDescriptorSets(h->device, &dsai, sets));
    h->font_desc_set = sets[0];
    h->navball_desc_set = sets[1];

    VkDescriptorImageInfo ii[2];
    memset(ii, 0, sizeof(ii));
    ii[0].sampler = h->font_sampler;    ii[0].imageView = h->font_tex.view;    ii[0].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    ii[1].sampler = h->navball_sampler; ii[1].imageView = h->navball_tex.view; ii[1].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    VkWriteDescriptorSet w[2];
    memset(w, 0, sizeof(w));
    for (int i = 0; i < 2; ++i) {
        w[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[i].dstSet = sets[i];
        w[i].dstBinding = 0;
        w[i].descriptorCount = 1;
        w[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w[i].pImageInfo = &ii[i];
    }
    vkUpdateDescriptorSets(h->device, 2, w, 0, NULL);

    /* 4. Pipelines */
    if (!hvk_create_pipelines(h, hud_render_pass, hdr_render_pass, shader_dir)) return false;

    /* 5. Static 3D NavBall sphere + dynamic per-frame HUD VB + static CPU batch */
    SimNavBallMesh nb_cpu = {0};
    if (!sim_navball_build_mesh(&nb_cpu, 28, 56)) return false;
    VkMemoryPropertyFlags hf = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    bool ok_nb =
        hvk_create_buf(h, (VkDeviceSize)nb_cpu.vertex_count * sizeof(SimNavBallVertex),
                       VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, nb_cpu.vertices, &h->navball_vb) &&
        hvk_create_buf(h, (VkDeviceSize)nb_cpu.index_count * sizeof(uint32_t),
                       VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hf, nb_cpu.indices, &h->navball_ib);
    h->navball_index_count = nb_cpu.index_count;
    sim_navball_mesh_free(&nb_cpu);
    if (!ok_nb) return false;

    for (uint32_t f = 0; f < SIM_HUD_VK_FRAMES; ++f) {
        if (!hvk_create_buf(h, (VkDeviceSize)SIM_HUD_GPU_MAX_VERTS * sizeof(SimHudGpuVertex),
                            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hf, NULL, &h->hud_vb[f])) {
            return false;
        }
    }

    h->cpu_batch.verts = (SimHudGpuVertex *)calloc(SIM_HUD_GPU_MAX_VERTS, sizeof(SimHudGpuVertex));
    h->cpu_batch.capacity = SIM_HUD_GPU_MAX_VERTS;
    h->cpu_batch.count = 0;
    return (h->cpu_batch.verts != NULL);
}

bool sim_hud_vk_prepare(SimHudVk *h,
                        uint32_t frame_idx,
                        const SimVessel *vessel,
                        const SimSolarSystem *sys,
                        float win_w,
                        float win_h,
                        const SimHudUiState *ui) {
    sim_hud_gpu_build(&h->cpu_batch, vessel, sys, win_w, win_h, ui);
    if (h->cpu_batch.count == 0) return true;

    uint32_t f = frame_idx % SIM_HUD_VK_FRAMES;
    VkDeviceSize bytes = (VkDeviceSize)h->cpu_batch.count * sizeof(SimHudGpuVertex);
    if (bytes > h->hud_vb[f].size) bytes = h->hud_vb[f].size;

    void *mapped = NULL;
    HVK_CHECK(vkMapMemory(h->device, h->hud_vb[f].memory, 0, bytes, 0, &mapped));
    memcpy(mapped, h->cpu_batch.verts, (size_t)bytes);
    vkUnmapMemory(h->device, h->hud_vb[f].memory);
    return true;
}

static bool hvk_project_point(const Mat4f *vp, float x, float y, float z,
                              float *out_ndc_x, float *out_ndc_y, float *out_w) {
    float cx = vp->m[0] * x + vp->m[4] * y + vp->m[8]  * z + vp->m[12];
    float cy = vp->m[1] * x + vp->m[5] * y + vp->m[9]  * z + vp->m[13];
    float cw = vp->m[3] * x + vp->m[7] * y + vp->m[11] * z + vp->m[15];
    if (cw <= 0.05f) return false;
    *out_ndc_x = cx / cw;
    *out_ndc_y = cy / cw;
    *out_w = cw;
    return true;
}

/* Signed distance from 3D ray (ro + t*rd, t > 0) to vertical cylinder [y0..y1] of radius rad at (cx, cz).
 * Returns negative inside cylinder, positive outside; sets *out_t to closest forward distance along ray. */
static double hvk_ray_cyl_sd(Vec3d ro, Vec3d rd, double cx, double cz,
                             double y0, double y1, double rad, double *out_t) {
    double ox = ro.x - cx;
    double oz = ro.z - cz;
    double a = rd.x * rd.x + rd.z * rd.z;
    double b = ox * rd.x + oz * rd.z;

    /* Find closest point on ray to cylinder axis segment [y0..y1] */
    double t = 0.0;
    if (a > 1.0e-9) {
        t = -b / a;
    } else {
        /* Ray nearly parallel to cylinder axis */
        double ym = 0.5 * (y0 + y1);
        t = (fabs(rd.y) > 1.0e-6) ? ((ym - ro.y) / rd.y) : 0.0;
    }
    if (t < 0.05) t = 0.05;

    /* Clamp Y to cylinder span and refine t against the end-cap planes if ray passes above/below */
    double py = ro.y + rd.y * t;
    if (py < y0 && fabs(rd.y) > 1.0e-6) {
        double tc = (y0 - ro.y) / rd.y;
        if (tc > 0.05) {
            double rx = ox + rd.x * tc, rz = oz + rd.z * tc;
            if (rx * rx + rz * rz < (rad + 2.0) * (rad + 2.0)) t = tc;
        }
    } else if (py > y1 && fabs(rd.y) > 1.0e-6) {
        double tc = (y1 - ro.y) / rd.y;
        if (tc > 0.05) {
            double rx = ox + rd.x * tc, rz = oz + rd.z * tc;
            if (rx * rx + rz * rz < (rad + 2.0) * (rad + 2.0)) t = tc;
        }
    }

    double fx = ox + rd.x * t;
    double fy = ro.y + rd.y * t;
    double fz = oz + rd.z * t;
    double dr = sqrt(fx * fx + fz * fz) - rad;
    double dy_signed = fmax(y0 - fy, fy - y1); /* < 0 inside [y0..y1], > 0 outside */

    *out_t = t;
    if (dr <= 0.0 && dy_signed <= 0.0) {
        return fmax(dr, dy_signed); /* True negative penetration depth inside cylinder! */
    }
    double dy = fmax(dy_signed, 0.0);
    double o_r = fmax(dr, 0.0);
    double o_y = fmax(dy, 0.0);
    return sqrt(o_r * o_r + o_y * o_y);
}

/* Signed distance from 3D ray (ro + t*rd, t > 0) to axis-aligned box [bmin..bmax].
 * Returns negative on solid hit, positive clearance otherwise. */
static double hvk_ray_aabb_sd(Vec3d ro, Vec3d rd, Vec3d bmin, Vec3d bmax, double *out_t) {
    Vec3d bc = vec3d_scale(vec3d_add(bmin, bmax), 0.5);
    double t_c = vec3d_dot(vec3d_sub(bc, ro), rd);
    if (t_c < 0.05) t_c = 0.05;

    /* Exact slab intersection first */
    double tmin = 0.05, tmax = 1.0e9;
    double r_o[3] = { ro.x, ro.y, ro.z };
    double r_d[3] = { rd.x, rd.y, rd.z };
    double lo[3]  = { bmin.x, bmin.y, bmin.z };
    double hi[3]  = { bmax.x, bmax.y, bmax.z };
    for (int k = 0; k < 3; ++k) {
        if (fabs(r_d[k]) < 1.0e-8) {
            if (r_o[k] < lo[k] || r_o[k] > hi[k]) { tmin = 1.0; tmax = 0.0; break; }
        } else {
            double inv = 1.0 / r_d[k];
            double t0 = (lo[k] - r_o[k]) * inv;
            double t1 = (hi[k] - r_o[k]) * inv;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tmin) tmin = t0;
            if (t1 < tmax) tmax = t1;
        }
    }

    if (tmax >= tmin) {
        double tm = 0.5 * (tmin + tmax);
        Vec3d p = vec3d_add(ro, vec3d_scale(rd, tm));
        double mx = fmin(p.x - bmin.x, bmax.x - p.x);
        double my = fmin(p.y - bmin.y, bmax.y - p.y);
        double mz = fmin(p.z - bmin.z, bmax.z - p.z);
        *out_t = tmin;
        return -fmin(mx, fmin(my, mz));
    }

    /* Closest point on ray to box center for smooth grazing edge softness */
    Vec3d p = vec3d_add(ro, vec3d_scale(rd, t_c));
    double dx = (p.x < bmin.x) ? (bmin.x - p.x) : ((p.x > bmax.x) ? (p.x - bmax.x) : 0.0);
    double dy = (p.y < bmin.y) ? (bmin.y - p.y) : ((p.y > bmax.y) ? (p.y - bmax.y) : 0.0);
    double dz = (p.z < bmin.z) ? (bmin.z - p.z) : ((p.z > bmax.z) ? (p.z - bmax.z) : 0.0);
    *out_t = t_c;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

static void hvk_apply_sd_occlusion(double sd, double t_hit, double ang_sun,
                                   float *io_vis, float *io_edge_diff) {
    if (t_hit <= 0.05) return;
    /* Apparent radius of the Sun disc projected at occluder distance t_hit */
    double sun_r = fmax(t_hit * ang_sun * 1.15, 0.06);
    if (sd <= -sun_r) {
        *io_vis = 0.0f;
        return;
    }
    if (sd < sun_r * 1.35) {
        float u = sim_clampf((float)((sd + sun_r) / (sun_r * 2.35)), 0.0f, 1.0f);
        float s = u * u * (3.0f - 2.0f * u);
        if (s < *io_vis) *io_vis = s;
        /* Grazing silhouette diffraction burst ("Diamond Ring" around rocket/ISS/mountain edge!) */
        float graze = 1.0f - fabsf(u * 2.0f - 0.95f);
        if (graze > 0.0f) {
            graze = graze * graze;
            if (graze > *io_edge_diff) *io_edge_diff = graze;
        }
    }
}

static void hvk_occlude_vessel(const SimVessel *v, Vec3d cam_pos_m, Vec3d sun_dir,
                               double ang_sun, float *io_vis, float *io_edge_diff) {
    if (!v || *io_vis <= 0.001f) return;
    Vec3d to_v = vec3d_sub(v->pos_m, cam_pos_m);
    double dist2 = vec3d_dot(to_v, to_v);
    if (dist2 > 1800.0 * 1800.0) return;

    /* Quick forward-hemisphere bounding sphere cull */
    double proj = vec3d_dot(to_v, sun_dir);
    if (proj < -80.0) return;
    Vec3d perp = vec3d_sub(to_v, vec3d_scale(sun_dir, fmax(proj, 0.0)));
    double bound_r = v->is_station ? 45.0 : (v->is_rover ? 5.0 : 85.0);
    if (vec3d_dot(perp, perp) > bound_r * bound_r) return;

    Quatd inv_att = sim_quatd_conj(v->att);
    Vec3d ro = quatd_rotate_vec3(inv_att, vec3d_sub(cam_pos_m, v->pos_m));
    Vec3d rd = quatd_rotate_vec3(inv_att, sun_dir);

    if (v->is_station) {
        double th = 0.0, sd = 0.0;
        if (v->station_variant == 1U) {
            /* Lunar Gateway core + giant ROSA solar wings */
            sd = hvk_ray_cyl_sd(ro, rd, 0.0, 0.0, -0.4, 16.0, 1.78, &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            double wl = 11.2 * fmax(v->solar_deploy, 0.1);
            sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(-2.6 - wl, 2.4, -1.65), vec3d_make(-2.4, 2.8, 1.65), &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(2.4, 2.4, -1.65), vec3d_make(2.6 + wl, 2.8, 1.65), &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
        } else {
            /* ISS: Core spine, Columbus/Kibo cross labs, 36m Truss & 8 giant solar wings */
            sd = hvk_ray_cyl_sd(ro, rd, 0.0, 0.0, 0.0, 22.6, 2.05, &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(-7.4, 18.2, -1.4), vec3d_make(6.2, 21.0, 1.4), &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(-18.2, 13.0, 1.0), vec3d_make(18.2, 14.6, 2.7), &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            static const double ax[4] = { -16.8, -12.6, 12.6, 16.8 };
            double wh = 10.8 * fmax(v->solar_deploy, 0.1);
            for (int a = 0; a < 4 && *io_vis > 0.001f; ++a) {
                sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(ax[a] - 1.32, 13.8 - 1.2 - wh, 1.72),
                                             vec3d_make(ax[a] + 1.32, 13.8 + 1.2 + wh, 1.98), &th);
                hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            }
        }
        return;
    }

    if (v->is_rover) {
        double th = 0.0, sd = 0.0;
        sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(-0.78, 0.64, -1.35), vec3d_make(0.78, 1.38, 1.25), &th);
        hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
        sd = hvk_ray_cyl_sd(ro, rd, 0.43, 0.75, 1.25, 2.55, 0.22, &th);
        hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
        return;
    }

    /* Standard Multi-Stage Rocket / Lander / Debris: exact per-part 3D cylinder & solar panel tests! */
    double y_shift = sim_vessel_active_bottom_y(v);
    for (int i = 0; i < v->bp.part_count && *io_vis > 0.001f; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage) continue;
        double y0 = (double)p->y_bottom_m - y_shift;
        double y1 = y0 + fmax((double)p->height_m, 0.35);
        double pr = fmax((double)fmaxf(p->radius_m, p->top_radius_m), 0.25);
        int sym = (p->symmetry > 0) ? p->symmetry : 1;

        if (p->type == SIM_PART_SOLAR_PANEL && v->solar_deploy > 0.15) {
            double span = fmax((double)p->height_m * 2.2 * v->solar_deploy, 1.5);
            for (int s = 0; s < sym && *io_vis > 0.001f; ++s) {
                double ang = 2.0 * SIM_PI * (double)s / (double)sym;
                double dx = cos(ang), dz = sin(ang);
                double r0 = (double)p->radial_offset_m;
                double cx = dx * (r0 + span * 0.5), cz = dz * (r0 + span * 0.5);
                double hx = fabs(dx) * span * 0.5 + 0.35;
                double hz = fabs(dz) * span * 0.5 + 0.35;
                double th = 0.0;
                double sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(cx - hx, y0, cz - hz),
                                                    vec3d_make(cx + hx, y1, cz + hz), &th);
                hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
            }
            continue;
        }

        for (int s = 0; s < sym && *io_vis > 0.001f; ++s) {
            double ang = 2.0 * SIM_PI * (double)s / (double)sym;
            double cx = (double)p->radial_offset_m * cos(ang);
            double cz = (double)p->radial_offset_m * sin(ang);
            double th = 0.0;
            double sd = hvk_ray_cyl_sd(ro, rd, cx, cz, y0, y1, pr * 0.96, &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, io_vis, io_edge_diff);
        }
    }
}

float sim_hud_eval_sun_visibility(const SimSolarSystem *sys,
                                  const SimWorld *world,
                                  const SimVessel *vessel,
                                  Vec3d cam_pos_m,
                                  Vec3d sun_dir,
                                  double sun_dist,
                                  bool pad_active,
                                  Vec3d pad_pos_m,
                                  Quatd pad_q,
                                  float *out_edge_diff) {
    float vis = 1.0f;
    float edge_diff = 0.0f;
    double r_sun = sys->bodies[SIM_BODY_SUN].radius_m;
    double ang_sun = asin(fmin(r_sun / fmax(sun_dist, 1.0e6), 0.999));

    /* 1. Celestial Bodies (Exact angular umbra/penumbra + Diamond Ring at planetary limb!) */
    int32_t nearest_solid = -1;
    double nearest_alt_m = 1.0e15;
    for (int i = 1; i < SIM_BODY_COUNT; ++i) {
        const SimCelestialBody *b = &sys->bodies[i];
        Vec3d to_b = vec3d_sub(b->pos_m, cam_pos_m);
        double d_b = vec3d_len(to_b);
        double alt_b = d_b - b->radius_m;
        if (sim_body_is_solid(b->surface_type) && alt_b < nearest_alt_m) {
            nearest_alt_m = alt_b;
            nearest_solid = i;
        }

        double proj = vec3d_dot(to_b, sun_dir);
        if (proj <= 0.0 || proj >= sun_dist) continue;
        Vec3d perp = vec3d_sub(to_b, vec3d_scale(sun_dir, proj));
        double d_perp = vec3d_len(perp);
        double ang_occ = asin(fmin((b->radius_m * 0.9985) / fmax(d_b, 1.0), 0.999));
        double ang_sep = atan2(d_perp, proj);

        if (ang_sep + ang_sun <= ang_occ) {
            vis = 0.0f;
            edge_diff = 0.0f;
            break;
        }
        if (ang_sep < ang_occ + ang_sun * 2.2) {
            float u = sim_clampf((float)((ang_sep - (ang_occ - ang_sun)) / fmax(ang_sun * 3.2, 1e-6)), 0.0f, 1.0f);
            float s = u * u * (3.0f - 2.0f * u);
            if (s < vis) vis = s;
            float graze = 1.0f - fabsf(u * 2.0f - 0.85f);
            if (graze > 0.0f) {
                graze = graze * graze;
                if (graze > edge_diff) edge_diff = graze;
            }
        }
    }

    /* 2. Local 3D Mountains & Crater Rims (8-step geometric horizon ray march when < 14 km AGL!) */
    if (vis > 0.001f && nearest_solid >= 1 && nearest_alt_m < 14000.0) {
        const SimCelestialBody *nb = &sys->bodies[nearest_solid];
        Vec3d rel_cam = vec3d_sub(cam_pos_m, nb->pos_m);
        Vec3d cam_up  = vec3d_norm(rel_cam);
        double sin_el = vec3d_dot(sun_dir, cam_up);
        if (sin_el < 0.55) {
            Quatd inv_bq = sim_quatd_conj(nb->rot_quat);
            static const double m_dists[8] = { 45.0, 140.0, 420.0, 1150.0, 2900.0, 6800.0, 14500.0, 26000.0 };
            for (int k = 0; k < 8 && vis > 0.001f; ++k) {
                double sd_m = m_dists[k];
                Vec3d p_rel = vec3d_add(rel_cam, vec3d_scale(sun_dir, sd_m));
                double r_p = vec3d_len(p_rel);
                if (r_p > nb->radius_m + 5200.0) break;
                Vec3d u_loc = quatd_rotate_vec3(inv_bq, vec3d_scale(p_rel, 1.0 / fmax(r_p, 1.0)));
                double gh = sim_terrain_height_dir_m(nearest_solid, nb->surface_type, nb->radius_m, u_loc);
                double clearance = (r_p - (nb->radius_m + gh));
                hvk_apply_sd_occlusion(clearance, sd_m, ang_sun, &vis, &edge_diff);
            }
        }
    }

    /* 3. Active Rocket / ISS / Gateway / Rover & Nearby World Entities (Stages, Landers, Boosters!) */
    if (vis > 0.001f) {
        if (world) {
            for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS && vis > 0.001f; ++i) {
                if (!world->entities[i].active) continue;
                hvk_occlude_vessel(&world->entities[i].vessel, cam_pos_m, sun_dir, ang_sun, &vis, &edge_diff);
            }
        } else if (vessel) {
            hvk_occlude_vessel(vessel, cam_pos_m, sun_dir, ang_sun, &vis, &edge_diff);
        }
    }

    /* 4. Earth Launchpad Service Tower Steel Truss */
    if (vis > 0.001f && pad_active) {
        Vec3d dp = vec3d_sub(pad_pos_m, cam_pos_m);
        if (vec3d_dot(dp, dp) < 550.0 * 550.0) {
            Quatd inv_pq = sim_quatd_conj(pad_q);
            Vec3d ro = quatd_rotate_vec3(inv_pq, vec3d_sub(cam_pos_m, pad_pos_m));
            Vec3d rd = quatd_rotate_vec3(inv_pq, sun_dir);
            double th = 0.0;
            /* Main umbilical launch tower lattice (+12.5m east of rocket, height 0..64m) */
            double sd = hvk_ray_aabb_sd(ro, rd, vec3d_make(9.6, 0.0, -3.2), vec3d_make(15.6, 64.0, 3.2), &th);
            hvk_apply_sd_occlusion(sd, th, ang_sun, &vis, &edge_diff);
        }
    }

    if (out_edge_diff) *out_edge_diff = (vis > 0.01f) ? edge_diff : 0.0f;
    return vis;
}

void sim_hud_vk_draw_scene_bloom(const SimHudVk *h,
                                 VkCommandBuffer cmd,
                                 const SimSolarSystem *sys,
                                 const SimWorld *world,
                                 const SimVessel *vessel,
                                 Vec3d cam_pos_m,
                                 const Mat4f *vp_macro,
                                 const Mat4f *vp_local,
                                 float aspect,
                                 bool map_mode,
                                 bool pad_active,
                                 Vec3d pad_pos_m,
                                 Quatd pad_q,
                                 float time_s) {
    if (!h->bloom_pipeline) return;
    float inv_asp = (aspect > 0.1f) ? (1.0f / aspect) : 1.0f;
    bool bound = false;

    /* 1. Next-Gen Solar Corona, Diffraction Starburst, Atmospheric God-Rays & Chromatic Lens Flares
     *    with FULL 3D Occlusion by Rockets, ISS/Gateway, Rovers, Tower, Mountains & Planets! */
    Vec3d to_sun = vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, cam_pos_m);
    double sun_dist = vec3d_len(to_sun);
    if (sun_dist > sys->bodies[SIM_BODY_SUN].radius_m * 1.12) {
        Vec3d sun_dir = vec3d_scale(to_sun, 1.0 / sun_dist);
        float sx, sy, sw;
        if (hvk_project_point(vp_macro,
                              (float)(sun_dir.x * 1000.0),
                              (float)(sun_dir.y * 1000.0),
                              (float)(sun_dir.z * 1000.0),
                              &sx, &sy, &sw)) {
            if (fabsf(sx) < 1.45f && fabsf(sy) < 1.45f) {
                float edge_diff = 0.0f;
                float vis = sim_hud_eval_sun_visibility(sys, map_mode ? NULL : world,
                                                        map_mode ? NULL : vessel,
                                                        cam_pos_m, sun_dir, sun_dist,
                                                        !map_mode && pad_active, pad_pos_m, pad_q,
                                                        &edge_diff);

                /* Sample local planetary atmosphere at camera for realistic Earth/Mars sky glare */
                float atmo_haze = 0.0f;
                float sun_low   = 0.0f;
                bool  is_mars_atmo = false;
                if (!map_mode) {
                    int32_t cur_body = vessel ? vessel->soi_body : SIM_BODY_EARTH;
                    if (cur_body >= 1 && cur_body < SIM_BODY_COUNT) {
                        const SimCelestialBody *cb = &sys->bodies[cur_body];
                        Vec3d rel_c = vec3d_sub(cam_pos_m, cb->pos_m);
                        double alt_c = vec3d_len(rel_c) - cb->radius_m;
                        double rho_c = 0.0, patm_c = 0.0;
                        sim_sample_atmosphere(cur_body, fmax(alt_c, 0.0), &rho_c, &patm_c);
                        if (cb->surface_type == SIM_SURF_MARS_LIKE) {
                            atmo_haze = sim_clampf((float)(patm_c / 0.006) * 0.72f, 0.0f, 0.75f);
                            is_mars_atmo = true;
                        } else if (cb->atmo_height_m > 100.0) {
                            atmo_haze = sim_clampf((float)patm_c, 0.0f, 1.0f);
                        }
                        if (atmo_haze > 0.02f) {
                            double el = vec3d_dot(sun_dir, vec3d_norm(rel_c));
                            sun_low = 1.0f - sim_smoothstepf(0.02f, 0.36f, (float)el);
                        }
                    }
                }

                float scr_edge = 1.0f - sim_smoothstepf(0.92f, 1.42f, fmaxf(fabsf(sx), fabsf(sy)));
                /* Diamond-ring grazing burst briefly amplifies crisp starburst spikes right at occlusion edge */
                float base_int = (vis + edge_diff * 0.32f * sim_smoothstepf(0.02f, 0.25f, vis)) * scr_edge;
                float inten = base_int * (0.68f + 0.24f * atmo_haze); /* HDR-calibrated for Dual-Kawase + AgX */

                if (inten > 0.01f) {
                    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->bloom_pipeline);
                    bound = true;

                    /* Pass 1A: Blinding Solar Core + Diffraction Starburst + God-Rays + Anamorphic Streak */
                    float rad_y = (0.58f + 0.44f * atmo_haze) * (0.82f + 0.22f * vis + 0.16f * edge_diff);
                    float sun_r = 1.00f;
                    float sun_g = is_mars_atmo ? sim_lerpf(0.92f, 0.72f, atmo_haze)
                                               : sim_lerpf(0.95f, sim_lerpf(0.92f, 0.68f, sun_low), atmo_haze);
                    float sun_b = is_mars_atmo ? sim_lerpf(0.84f, 0.48f, atmo_haze)
                                               : sim_lerpf(0.88f, sim_lerpf(0.76f, 0.32f, sun_low), atmo_haze);

                    SimBloomPush bpc = {0};
                    bpc.rect[0] = sx;
                    bpc.rect[1] = sy;
                    bpc.rect[2] = rad_y * inv_asp * 1.42f;
                    bpc.rect[3] = rad_y;
                    bpc.color_intensity[0] = sun_r;
                    bpc.color_intensity[1] = sun_g;
                    bpc.color_intensity[2] = sun_b;
                    bpc.color_intensity[3] = inten;
                    bpc.params[0] = sim_lerpf(56.0f, 18.0f, atmo_haze); /* Razor vacuum core vs wide Earth glare */
                    bpc.params[1] = sim_lerpf(0.78f, 0.46f, atmo_haze); /* Anamorphic horizontal streak */
                    bpc.params[2] = sim_lerpf(0.16f, 0.24f, atmo_haze); /* Chromatic corona ring */
                    bpc.params[3] = time_s;
                    bpc.extra[0]  = 1.0f;                               /* Mode 1: Cinematic Sun Optics */
                    bpc.extra[1]  = atmo_haze;
                    bpc.extra[2]  = edge_diff;
                    bpc.extra[3]  = sx * 0.45f - sy * 0.35f;            /* Subtle aperture rotation as camera orbits */

                    vkCmdPushConstants(cmd, h->bloom_pipe_layout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(SimBloomPush), &bpc);
                    vkCmdDraw(cmd, 6, 1, 0, 0);

                    /* Pass 1B: 5 Multi-Element Optical Camera Lens Flare Ghosts along reflection axis (-sx, -sy) */
                    float ghost_vis = vis * scr_edge * (1.0f - sim_smoothstepf(0.95f, 1.30f, hypotf(sx, sy)));
                    if (ghost_vis > 0.03f) {
                        static const float g_pos[5]   = {  0.52f,  0.16f, -0.34f, -0.78f, -1.24f };
                        static const float g_rad[5]   = {  0.075f, 0.045f, 0.095f, 0.058f, 0.145f };
                        static const float g_ring[5]  = {  0.35f,  0.10f,  0.75f,  0.22f,  0.88f };
                        static const float g_int[5]   = {  0.18f,  0.14f,  0.17f,  0.15f,  0.13f };
                        static const float g_col[5][3] = {
                            { 0.42f, 0.82f, 1.00f }, /* Cool cyan coating reflection */
                            { 1.00f, 0.88f, 0.48f }, /* Warm gold inner lens element */
                            { 0.32f, 0.94f, 0.72f }, /* Emerald-teal chromatic ring */
                            { 1.00f, 0.62f, 0.28f }, /* Warm amber bokeh hexagon */
                            { 0.56f, 0.44f, 1.00f }  /* Faint outer violet-blue halo */
                        };
                        for (int gi = 0; gi < 5; ++gi) {
                            float gx = sx * g_pos[gi];
                            float gy = sy * g_pos[gi];
                            if (fabsf(gx) > 1.25f || fabsf(gy) > 1.25f) continue;
                            SimBloomPush gpc = {0};
                            gpc.rect[0] = gx;
                            gpc.rect[1] = gy;
                            gpc.rect[2] = g_rad[gi] * inv_asp;
                            gpc.rect[3] = g_rad[gi];
                            gpc.color_intensity[0] = g_col[gi][0];
                            gpc.color_intensity[1] = g_col[gi][1];
                            gpc.color_intensity[2] = g_col[gi][2];
                            gpc.color_intensity[3] = g_int[gi] * ghost_vis * (0.85f + 0.35f * edge_diff);
                            gpc.params[0] = 6.0f;
                            gpc.params[1] = 0.0f;
                            gpc.params[2] = g_ring[gi]; /* 0 = solid hex bokeh, 1 = crisp chromatic hex ring */
                            gpc.params[3] = time_s;
                            gpc.extra[0]  = 2.0f;       /* Mode 2: Optical Hexagonal Lens Ghost */
                            gpc.extra[1]  = atmo_haze;
                            gpc.extra[2]  = edge_diff;
                            gpc.extra[3]  = (float)gi * 0.42f;
                            vkCmdPushConstants(cmd, h->bloom_pipe_layout,
                                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                               0, sizeof(SimBloomPush), &gpc);
                            vkCmdDraw(cmd, 6, 1, 0, 0);
                        }
                    }
                }
            }
        }
    }

    /* 2. Active Rocket Engine / Plume Optical Bloom (FLY mode) */
    if (!map_mode && vp_local && vessel && vessel->current_thrust_n > 10.0) {
        Vec3d nose_w = quatd_rotate_vec3(vessel->att, vec3d_make(0.0, 1.0, 0.0));
        Vec3d noz_rel = vec3d_sub(vec3d_sub(vessel->pos_m, vec3d_scale(nose_w, 1.8)), cam_pos_m);
        double dist_m = vec3d_len(noz_rel);
        float px, py, pw;
        if (dist_m > 2.0 && dist_m < 8000.0 &&
            hvk_project_point(vp_local, (float)noz_rel.x, (float)noz_rel.y, (float)noz_rel.z,
                              &px, &py, &pw)) {
            if (fabsf(px) < 1.20f && fabsf(py) < 1.20f) {
                float p_atm = sim_clampf((float)vessel->atmo_pressure_atm, 0.0f, 1.0f);
                float thr = sim_clampf((float)vessel->throttle, 0.0f, 1.0f);
                float flick = 0.94f + 0.06f * sinf(time_s * 54.0f);
                float rad_y = sim_clampf(18.0f / (float)dist_m, 0.05f, 0.36f) * (0.6f + 0.5f * thr);

                if (!bound) {
                    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->bloom_pipeline);
                }
                SimBloomPush bpc = {0};
                bpc.rect[0] = px; bpc.rect[1] = py;
                bpc.rect[2] = rad_y * inv_asp;
                bpc.rect[3] = rad_y;
                bpc.color_intensity[0] = sim_lerpf(0.36f, 1.00f, p_atm);
                bpc.color_intensity[1] = sim_lerpf(0.58f, 0.56f, p_atm);
                bpc.color_intensity[2] = sim_lerpf(1.00f, 0.14f, p_atm);
                bpc.color_intensity[3] = (0.28f + 0.42f * thr) * flick * sim_lerpf(0.68f, 1.0f, p_atm);
                bpc.params[0] = 14.0f;
                bpc.params[1] = 0.18f * p_atm;
                bpc.params[2] = 0.0f;
                bpc.params[3] = time_s;
                bpc.extra[0]  = 0.0f; /* Mode 0: Engine Plume Glow */
                vkCmdPushConstants(cmd, h->bloom_pipe_layout,
                                   VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                   0, sizeof(SimBloomPush), &bpc);
                vkCmdDraw(cmd, 6, 1, 0, 0);
            }
        }
    }
}

void sim_hud_vk_render(const SimHudVk *h,
                       VkCommandBuffer cmd,
                       uint32_t frame_idx,
                       const SimVessel *vessel,
                       const SimSolarSystem *sys,
                       float win_w,
                       float win_h) {
    if (h->cpu_batch.count == 0 || win_w < 64.0f || win_h < 64.0f) return;

    /* 1. Draw True 3D GPU NavBall Sphere first (HUD bezel & vector icons composite cleanly on top) */
    if (h->navball_index_count > 0 && h->cpu_batch.nav_rad_px > 10.0f) {
        Mat4f rot = sim_navball_compute_rot_matrix(vessel, sys);
        SimNavBallPush nb = {0};
        memcpy(nb.rot_mat, rot.m, sizeof(nb.rot_mat));
        nb.ndc_rect[0] = (h->cpu_batch.nav_cx_px / win_w) * 2.0f - 1.0f;
        nb.ndc_rect[1] = (h->cpu_batch.nav_cy_px / win_h) * 2.0f - 1.0f;
        nb.ndc_rect[2] = (h->cpu_batch.nav_rad_px / win_w) * 2.0f;
        nb.ndc_rect[3] = (h->cpu_batch.nav_rad_px / win_h) * 2.0f;
        nb.shade_params[0] = -0.35f;
        nb.shade_params[1] = -0.45f;
        nb.shade_params[2] =  0.82f;
        nb.shade_params[3] =  1.00f;

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->navball_pipeline);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->navball_pipe_layout,
                                0, 1, &h->navball_desc_set, 0, NULL);
        vkCmdPushConstants(cmd, h->navball_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimNavBallPush), &nb);
        VkDeviceSize off = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &h->navball_vb.buffer, &off);
        vkCmdBindIndexBuffer(cmd, h->navball_ib.buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, h->navball_index_count, 1, 0, 0, 0);
    }

    /* 2. Draw Single-Batch Modern Glass HUD + Anti-Aliased SDF Text & Vector Icons */
    uint32_t f = frame_idx % SIM_HUD_VK_FRAMES;
    SimHudGpuPush hp = {0};
    hp.screen_size[0] = win_w;
    hp.screen_size[1] = win_h;
    hp.sdf_softness   = 0.065f;
    hp.shadow_alpha   = 0.72f;

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->hud_pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->hud_pipe_layout,
                            0, 1, &h->font_desc_set, 0, NULL);
    vkCmdPushConstants(cmd, h->hud_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimHudGpuPush), &hp);
    VkDeviceSize off0 = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &h->hud_vb[f].buffer, &off0);
    vkCmdDraw(cmd, h->cpu_batch.count, 1, 0, 0);
}

void sim_hud_vk_shutdown(SimHudVk *h) {
    if (!h) return;
    free(h->cpu_batch.verts);
    h->cpu_batch.verts = NULL;
    h->cpu_batch.count = 0;
    h->cpu_batch.capacity = 0;

    if (!h->device) return;
    vkDeviceWaitIdle(h->device);

    for (uint32_t f = 0; f < SIM_HUD_VK_FRAMES; ++f) {
        hvk_destroy_buf(h->device, &h->hud_vb[f]);
    }
    hvk_destroy_buf(h->device, &h->navball_vb);
    hvk_destroy_buf(h->device, &h->navball_ib);

    hvk_destroy_tex(h->device, &h->font_tex);
    hvk_destroy_tex(h->device, &h->navball_tex);
    if (h->font_sampler) vkDestroySampler(h->device, h->font_sampler, NULL);
    if (h->navball_sampler) vkDestroySampler(h->device, h->navball_sampler, NULL);

    if (h->hud_pipeline) vkDestroyPipeline(h->device, h->hud_pipeline, NULL);
    if (h->hud_pipe_layout) vkDestroyPipelineLayout(h->device, h->hud_pipe_layout, NULL);
    if (h->navball_pipeline) vkDestroyPipeline(h->device, h->navball_pipeline, NULL);
    if (h->navball_pipe_layout) vkDestroyPipelineLayout(h->device, h->navball_pipe_layout, NULL);
    if (h->bloom_pipeline) vkDestroyPipeline(h->device, h->bloom_pipeline, NULL);
    if (h->bloom_pipe_layout) vkDestroyPipelineLayout(h->device, h->bloom_pipe_layout, NULL);

    if (h->desc_pool) vkDestroyDescriptorPool(h->device, h->desc_pool, NULL);
    if (h->desc_layout) vkDestroyDescriptorSetLayout(h->device, h->desc_layout, NULL);

    memset(h, 0, sizeof(*h));
}
