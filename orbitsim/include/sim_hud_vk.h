#ifndef SIM_HUD_VK_H
#define SIM_HUD_VK_H

#include "sim_hud_gpu.h"
#include "sim_world.h"
#include <string.h>
#include <vulkan/vulkan.h>

#define SIM_HUD_VK_FRAMES 2

/* 64 bytes: multi-mode optical Bloom, Solar God-Rays & Chromatic Lens Flare Ghosts */
typedef struct {
    float rect[4];            /* xy = center NDC, zw = half-size NDC */
    float color_intensity[4]; /* rgb = linear glow color, w = intensity */
    float params[4];          /* x = coreSharp, y = streak, z = ring/hexRing, w = time */
    float extra[4];           /* x = mode (0=plume, 1=sunRays, 2=lensGhost), y = atmoHaze, z = edgeDiff, w = rotRad */
} SimBloomPush;

typedef struct {
    VkBuffer buffer;
    VkDeviceMemory memory;
    VkDeviceSize size;
} HudGpuBuf;

typedef struct {
    VkImage image;
    VkDeviceMemory memory;
    VkImageView view;
    uint32_t mip_levels;
} HudGpuTex;

typedef struct {
    VkPhysicalDevice phys;
    VkDevice device;
    VkQueue graphics_queue;
    VkCommandPool cmd_pool;
    bool aniso_ok;
    float max_aniso;
    bool mip_blit_ok;

    /* Procedural SDF Font (R8) + 3D NavBall (RGBA8) textures */
    HudGpuTex font_tex;
    HudGpuTex navball_tex;
    VkSampler font_sampler;
    VkSampler navball_sampler;

    /* Shared single-sampler descriptor layout + 2 sets (font & navball) */
    VkDescriptorSetLayout desc_layout;
    VkDescriptorPool desc_pool;
    VkDescriptorSet font_desc_set;
    VkDescriptorSet navball_desc_set;

    /* Pipelines: 2D SDF GPU HUD, 3D GPU NavBall, Additive Optical Bloom */
    VkPipelineLayout hud_pipe_layout;
    VkPipeline hud_pipeline;
    VkPipelineLayout navball_pipe_layout;
    VkPipeline navball_pipeline;
    VkPipelineLayout bloom_pipe_layout;
    VkPipeline bloom_pipeline;

    /* Static 3D NavBall sphere + per-frame dynamic HUD vertex buffers */
    HudGpuBuf navball_vb;
    HudGpuBuf navball_ib;
    uint32_t navball_index_count;
    HudGpuBuf hud_vb[SIM_HUD_VK_FRAMES];
    SimHudGpuBatch cpu_batch;
} SimHudVk;

bool sim_hud_vk_init(SimHudVk *h,
                     VkPhysicalDevice phys,
                     VkDevice device,
                     VkQueue graphics_queue,
                     VkCommandPool cmd_pool,
                     VkRenderPass main_render_pass,
                     bool aniso_ok,
                     float max_aniso,
                     bool mip_blit_ok,
                     const char *shader_dir);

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
                        const char *shader_dir);

/* Updates CPU HUD batch & uploads vertex data for the current frame */
bool sim_hud_vk_prepare(SimHudVk *h,
                        uint32_t frame_idx,
                        const SimVessel *vessel,
                        const SimSolarSystem *sys,
                        float win_w,
                        float win_h,
                        const SimHudUiState *ui);

/* Evaluates exact 3D Sun visibility [0..1] & grazing diamond-ring diffraction [0..1]
 * against all planets, 3D mountains/craters, launch tower, active vessel/ISS/rover & nearby entities */
float sim_hud_eval_sun_visibility(const SimSolarSystem *sys,
                                  const SimWorld *world,
                                  const SimVessel *vessel,
                                  Vec3d cam_pos_m,
                                  Vec3d sun_dir,
                                  double sun_dist,
                                  bool pad_active,
                                  Vec3d pad_pos_m,
                                  Quatd pad_q,
                                  float *out_edge_diff);

/* Draws additive Solar Rays, Atmospheric Glare, Chromatic Lens Flares & Engine Plume Bloom
 * with full 3D occlusion by spacecraft, stations, rovers, mountains & planets */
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
                                 float time_s);

/* Draws blinding orange-white additive optical Bloom flash at an active 3D explosion fireball */
static inline void sim_hud_vk_draw_explosion_bloom(const SimHudVk *h,
                                                   VkCommandBuffer cmd,
                                                   Vec3d cam_pos_m,
                                                   const Mat4f *vp_local,
                                                   float aspect,
                                                   Vec3d flash_world_pos_m,
                                                   float intensity,
                                                   float radius_m,
                                                   float time_s) {
    if (!h || !h->bloom_pipeline || !vp_local || intensity <= 0.01f) return;
    Vec3d rel = vec3d_sub(flash_world_pos_m, cam_pos_m);
    double dist_m = vec3d_len(rel);
    if (dist_m < 1.5 || dist_m > 22000.0) return;

    float x = (float)rel.x, y = (float)rel.y, z = (float)rel.z;
    float cx = vp_local->m[0]*x + vp_local->m[4]*y + vp_local->m[8]*z  + vp_local->m[12];
    float cy = vp_local->m[1]*x + vp_local->m[5]*y + vp_local->m[9]*z  + vp_local->m[13];
    float cw = vp_local->m[3]*x + vp_local->m[7]*y + vp_local->m[11]*z + vp_local->m[15];
    if (cw <= 0.05f) return;
    float px = cx / cw, py = cy / cw;
    if (fabsf(px) > 1.35f || fabsf(py) > 1.35f) return;

    float inv_asp = (aspect > 0.1f) ? (1.0f / aspect) : 1.0f;
    float rad_y = sim_clampf((radius_m * 4.8f) / (float)dist_m, 0.12f, 0.95f);
    float edge  = 1.0f - sim_smoothstepf(0.95f, 1.35f, fmaxf(fabsf(px), fabsf(py)));
    float inten = intensity * edge;
    if (inten <= 0.01f) return;

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, h->bloom_pipeline);
    SimBloomPush bpc = {0};
    bpc.rect[0] = px; bpc.rect[1] = py;
    bpc.rect[2] = rad_y * inv_asp * 1.18f;
    bpc.rect[3] = rad_y;
    bpc.color_intensity[0] = 1.00f;
    bpc.color_intensity[1] = 0.52f;
    bpc.color_intensity[2] = 0.12f;
    bpc.color_intensity[3] = inten;
    bpc.params[0] = 7.5f;  /* wide blinding fireball core */
    bpc.params[1] = 0.42f; /* hot horizontal anamorphic shock streak */
    bpc.params[2] = 0.14f; /* faint shockwave halo ring */
    bpc.params[3] = time_s;
    vkCmdPushConstants(cmd, h->bloom_pipe_layout,
                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof(SimBloomPush), &bpc);
    vkCmdDraw(cmd, 6, 1, 0, 0);
}

/* Renders true 3D GPU NavBall sphere followed by single-batch SDF HUD & icons */
void sim_hud_vk_render(const SimHudVk *h,
                       VkCommandBuffer cmd,
                       uint32_t frame_idx,
                       const SimVessel *vessel,
                       const SimSolarSystem *sys,
                       float win_w,
                       float win_h);

/* Uploads h->cpu_batch directly after external modules append HUD overlays */
static inline bool sim_hud_vk_upload_batch(SimHudVk *h, uint32_t frame_idx) {
    if (!h || h->cpu_batch.count == 0) return true;
    uint32_t f = frame_idx % SIM_HUD_VK_FRAMES;
    VkDeviceSize bytes = (VkDeviceSize)h->cpu_batch.count * sizeof(SimHudGpuVertex);
    if (bytes > h->hud_vb[f].size) bytes = h->hud_vb[f].size;
    void *mapped = NULL;
    if (vkMapMemory(h->device, h->hud_vb[f].memory, 0, bytes, 0, &mapped) != VK_SUCCESS) {
        return false;
    }
    memcpy(mapped, h->cpu_batch.verts, (size_t)bytes);
    vkUnmapMemory(h->device, h->hud_vb[f].memory);
    return true;
}

void sim_hud_vk_shutdown(SimHudVk *h);

#endif /* SIM_HUD_VK_H */
