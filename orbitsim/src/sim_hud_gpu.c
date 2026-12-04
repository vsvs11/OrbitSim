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

static bool hvk_create_pipelines(SimHudVk *h, VkRenderPass main_render_pass, const char *shader_dir) {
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
    pci.renderPass = main_render_pass;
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
    if (!hvk_create_pipelines(h, main_render_pass, shader_dir)) return false;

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

static float hvk_sun_visibility(const SimSolarSystem *sys, Vec3d cam_pos_m, Vec3d sun_dir, double sun_dist) {
    float vis = 1.0f;
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        if (i == SIM_BODY_SUN) continue;
        Vec3d to_b = vec3d_sub(sys->bodies[i].pos_m, cam_pos_m);
        double proj = vec3d_dot(to_b, sun_dir);
        if (proj <= 0.0 || proj >= sun_dist) continue;
        Vec3d perp = vec3d_sub(to_b, vec3d_scale(sun_dir, proj));
        double d_perp = vec3d_len(perp);
        double r_occ = sys->bodies[i].radius_m * 0.996;
        if (d_perp < r_occ) return 0.0f;
        if (d_perp < r_occ * 1.035) {
            float t = (float)((d_perp - r_occ) / (r_occ * 0.035));
            vis *= t * t * (3.0f - 2.0f * t);
        }
    }
    return vis;
}

void sim_hud_vk_draw_scene_bloom(const SimHudVk *h,
                                 VkCommandBuffer cmd,
                                 const SimSolarSystem *sys,
                                 const SimVessel *vessel,
                                 Vec3d cam_pos_m,
                                 const Mat4f *vp_macro,
                                 const Mat4f *vp_local,
                                 float aspect,
                                 bool map_mode,
                                 float time_s) {
    if (!h->bloom_pipeline) return;
    float inv_asp = (aspect > 0.1f) ? (1.0f / aspect) : 1.0f;
    bool bound = false;

    /* 1. Sun Optical Corona + Anamorphic Lens Flare (occluded by planets/horizon) */
    Vec3d to_sun = vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, cam_pos_m);
    double sun_dist = vec3d_len(to_sun);
    if (sun_dist > sys->bodies[SIM_BODY_SUN].radius_m * 1.15) {
        Vec3d sun_dir = vec3d_scale(to_sun, 1.0 / sun_dist);
        float sx, sy, sw;
        if (hvk_project_point(vp_macro,
                              (float)(sun_dir.x * 1000.0),
                              (float)(sun_dir.y * 1000.0),
                              (float)(sun_dir.z * 1000.0),
                              &sx, &sy, &sw)) {
            if (fabsf(sx) < 1.35f && fabsf(sy) < 1.35f) {
                float vis = hvk_sun_visibility(sys, cam_pos_m, sun_dir, sun_dist);
                float edge = 1.0f - sim_smoothstepf(0.88f, 1.32f, fmaxf(fabsf(sx), fabsf(sy)));
                float inten = vis * edge * 0.72f;
                if (inten > 0.01f) {
                    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->bloom_pipeline);
                    bound = true;
                    float rad_y = 0.34f;
                    SimBloomPush bpc = {0};
                    bpc.rect[0] = sx; bpc.rect[1] = sy;
                    bpc.rect[2] = rad_y * inv_asp * 1.45f;
                    bpc.rect[3] = rad_y;
                    bpc.color_intensity[0] = 1.00f;
                    bpc.color_intensity[1] = 0.86f;
                    bpc.color_intensity[2] = 0.62f;
                    bpc.color_intensity[3] = inten;
                    bpc.params[0] = 28.0f; /* sharp solar core */
                    bpc.params[1] = 0.55f; /* horizontal anamorphic streak */
                    bpc.params[2] = 0.08f; /* subtle optical ring */
                    bpc.params[3] = time_s;
                    vkCmdPushConstants(cmd, h->bloom_pipe_layout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(SimBloomPush), &bpc);
                    vkCmdDraw(cmd, 6, 1, 0, 0);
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
