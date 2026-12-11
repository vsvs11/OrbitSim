#ifndef CRAFT_VK_H
#define CRAFT_VK_H

#include "sim_craft_gfx.h"
#include "sim_terrain.h"
#include "sim_scatter.h"
#include "sim_jobs.h"
#include "sim_world.h"
#include "sim_iva.h"
#include <vulkan/vulkan.h>

#define CRAFT_VK_FRAMES          2U
#define CRAFT_ACTIVE_MAX_VERTS   32768U
#define CRAFT_ACTIVE_MAX_INDICES 65536U
#define CRAFT_IVA_STATIC_MAX_VERTS   SIM_IVA_STATIC_MAX_VERTS
#define CRAFT_IVA_STATIC_MAX_INDICES SIM_IVA_STATIC_MAX_INDICES
#define CRAFT_IVA_MAX_VERTS          SIM_IVA_DYN_MAX_VERTS
#define CRAFT_IVA_MAX_INDICES        SIM_IVA_DYN_MAX_INDICES
#define CRAFT_MAX_RENDER_PARTS   512U
#define CRAFT_PARTICLE_VERTS_PER 6U  /* 2-triangle volumetric procedural cloud quad (4x faster!) */
#define CRAFT_PARTICLE_MAX_VERTS (CRAFT_MAX_RENDER_PARTS * CRAFT_PARTICLE_VERTS_PER)

typedef struct {
    VkBuffer buffer;
    VkDeviceMemory memory;
    VkDeviceSize size;
} CraftGpuBuf;

typedef struct {
    CraftGpuBuf vb;
    CraftGpuBuf ib;
    uint32_t index_count;
} CraftGpuMesh;

typedef struct {
    VkImage image;
    VkDeviceMemory memory;
    VkImageView view;
    uint32_t mip_levels;
} CraftGpuTex;

typedef struct {
    uint32_t entity_id;
    int32_t built_stage;
    CraftGpuMesh mesh;
} CraftEntityGpuSlot;

typedef struct {
    VkPhysicalDevice phys;
    VkDevice device;
    VkQueue graphics_queue;
    VkCommandPool cmd_pool;
    bool aniso_ok;
    float max_aniso;
    bool mip_blit_ok;

    /* Shadow map (1024x1024 depth-only pass, hardware PCF via sampler2DShadow) */
    VkFormat shadow_format;
    VkImage shadow_image;
    VkDeviceMemory shadow_memory;
    VkImageView shadow_view;
    VkRenderPass shadow_render_pass;
    VkFramebuffer shadow_framebuffer;
    VkSampler shadow_sampler;
    VkPipelineLayout shadow_pipe_layout;
    VkPipeline shadow_pipeline;

    /* 1024x1024 PBR Craft Atlas (Albedo, Normal, ORM) + 512x512 Seamless Apollo Regolith Detail */
    CraftGpuTex atlas_albedo;
    CraftGpuTex atlas_normal;
    CraftGpuTex atlas_orm;
    CraftGpuTex terrain_detail;
    CraftGpuTex terrain_macro;
    VkSampler atlas_sampler;
    VkSampler terrain_detail_sampler;

    /* Descriptors & per-frame Shadow UBO */
    VkDescriptorSetLayout desc_layout;
    VkDescriptorPool desc_pool;
    VkDescriptorSet desc_sets[CRAFT_VK_FRAMES];
    CraftGpuBuf shadow_ubo[CRAFT_VK_FRAMES];

    /* Cook-Torrance PBR + 2x2 PCF Craft Pipeline + Dedicated Lightweight Terrain Pipeline */
    VkPipelineLayout pbr_pipe_layout;
    VkPipeline pbr_pipeline;
    VkPipeline terrain_pipeline;

    /* Depth-tested 3D Particle Pipelines (dark soot smoke + glowing fireball/sparks/pyro/RCS) */
    VkPipelineLayout particle_pipe_layout;
    VkPipeline particle_pipeline;
    VkPipeline smoke_pipeline;
    CraftGpuBuf particle_vb[CRAFT_VK_FRAMES];
    uint32_t particle_smoke_count[CRAFT_VK_FRAMES];
    uint32_t particle_vert_count[CRAFT_VK_FRAMES];
    SimVertex *particle_scratch;

    /* Double-buffered dynamic active-vessel buffers (live TVC with zero waitIdle/malloc) */
    CraftGpuBuf active_vb[CRAFT_VK_FRAMES];
    CraftGpuBuf active_ib[CRAFT_VK_FRAMES];
    uint32_t active_index_count[CRAFT_VK_FRAMES];
    uint32_t active_cached_id;
    int32_t active_cached_stage;
    SimTvcState active_cached_tvc;
    uint32_t active_sync_dirty_mask; /* Bitmask of frames needing upload */
    SimCraftMesh active_scratch;     /* Reusable CPU scratch mesh (zero frame malloc) */

    /* Multi-vessel & physical debris static GPU mesh pool (up to 64 world entities) */
    CraftEntityGpuSlot entity_slots[SIM_WORLD_MAX_VESSELS];

    /* Double-buffered dynamic local planetary terrain clipmap (zero waitIdle, all planets & moons) */
    CraftGpuBuf terrain_vb[CRAFT_VK_FRAMES];
    CraftGpuBuf terrain_ib[CRAFT_VK_FRAMES];
    uint32_t terrain_index_count[CRAFT_VK_FRAMES];
    uint32_t terrain_sync_dirty_mask;
    SimTerrainPatch terrain_patch;
    SimTerrainMesh terrain_scratch;

    CraftGpuBuf scatter_vb[CRAFT_VK_FRAMES];
    CraftGpuBuf scatter_ib[CRAFT_VK_FRAMES];
    uint32_t scatter_index_count[CRAFT_VK_FRAMES];
    uint32_t scatter_sync_dirty_mask;
    uint32_t scatter_built_track_ver;
    SimScatterState scatter_state;
    SimCraftMesh scatter_scratch;

    /* Split Static + Double-Buffered Dynamic 3D NASA Orion IVA Cockpit buffers (60 FPS V3D):
     *   iva_static_mesh : uploaded ONCE lazily (cone, hatch, 4 windows + 96 bolts, seats, struts, DU frames)
     *   iva_vb / iva_ib : double-buffered moving controls (64 switches, 60 bezel btns, STAGE guard, THC/RHC) */
    CraftGpuMesh iva_static_mesh;
    uint32_t iva_static_version;
    CraftGpuBuf iva_vb[CRAFT_VK_FRAMES];
    CraftGpuBuf iva_ib[CRAFT_VK_FRAMES];
    uint32_t iva_index_count[CRAFT_VK_FRAMES];
    CraftGpuBuf iva_emissive_tri_vb[CRAFT_VK_FRAMES];
    uint32_t iva_emissive_tri_count[CRAFT_VK_FRAMES];
    CraftGpuBuf iva_emissive_line_vb[CRAFT_VK_FRAMES];
    uint32_t iva_emissive_line_count[CRAFT_VK_FRAMES];

    /* Legacy single-vessel, compact launchpad & charred impact crater meshes */
    CraftGpuMesh vessel_mesh;
    CraftGpuMesh pad_mesh;
    CraftGpuMesh hangar_mesh;
    CraftGpuMesh crater_mesh;

    /* Cached frame lighting for multi-entity shadow casting & lit volumetric smoke */
    Vec3d shadow_light_eye_m;
    Mat4f shadow_light_vp;
    float smoke_sun_view[4];
} CraftVk;

/* Stage 5 initializer with optional SimJobSystem for parallel 1024x1024 PBR atlas baking */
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
                      SimJobSystem *jobs);

/* Legacy wrapper (passes jobs = NULL) */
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
                   const SimVessel *vessel);

bool craft_vk_rebuild_vessel(CraftVk *c, const SimVessel *vessel);

bool craft_vk_update_shadows(CraftVk *c, uint32_t frame_idx, const SimCraftShadowUBO *ubo);

/* Synchronizes active vessel (live TVC), nearby debris/vessels, and 3D particles for frame_idx */
bool craft_vk_sync_world(CraftVk *c,
                         uint32_t frame_idx,
                         SimWorld *world,
                         Vec3d cam_pos_m,
                         const Mat4f *view_mat);

/* Legacy shadow pass (uses vessel_mesh) */
void craft_vk_record_shadow_pass(const CraftVk *c,
                                 VkCommandBuffer cmd,
                                 const SimCraftShadowUBO *ubo,
                                 bool draw_pad);

/* Stage 5 shadow pass (uses double-buffered live-TVC active_vb/ib[frame_idx]) */
void craft_vk_record_shadow_pass_world(const CraftVk *c,
                                       VkCommandBuffer cmd,
                                       uint32_t frame_idx,
                                       const SimCraftShadowUBO *ubo,
                                       const SimWorld *world,
                                       Vec3d shadow_anchor_m,
                                       bool draw_pad);

void craft_vk_draw_pad(const CraftVk *c,
                       VkCommandBuffer cmd,
                       uint32_t frame_idx,
                       const SimCraftPush *pc);

void craft_vk_draw_hangar(const CraftVk *c,
                          VkCommandBuffer cmd,
                          uint32_t frame_idx,
                          const SimCraftPush *pc);

void craft_vk_draw_vessel(const CraftVk *c,
                          VkCommandBuffer cmd,
                          uint32_t frame_idx,
                          const SimCraftPush *pc);

/* Draws active vessel (live TVC + shadows) + all nearby physical debris & spacecraft in SimWorld */
void craft_vk_draw_world_entities(const CraftVk *c,
                                  VkCommandBuffer cmd,
                                  uint32_t frame_idx,
                                  const SimWorld *world,
                                  Vec3d cam_pos_m,
                                  const Mat4f *vp_local,
                                  Vec3d sun_pos_m,
                                  bool run_shadows,
                                  float time_s);

/* Synchronizes double-buffered local planetary terrain clipmap with velocity-lead (below 90 km AGL) */
bool craft_vk_sync_terrain_vel(CraftVk *c,
                               uint32_t frame_idx,
                               const SimSolarSystem *sys,
                               int32_t body_idx,
                               Vec3d focus_pos_m,
                               double focus_alt_m,
                               Vec3d focus_surf_vel_mps,
                               Vec3d sun_pos_m,
                               SimJobSystem *jobs);

/* Legacy wrapper (passes zero surface velocity) */
bool craft_vk_sync_terrain(CraftVk *c,
                           uint32_t frame_idx,
                           const SimSolarSystem *sys,
                           int32_t body_idx,
                           Vec3d focus_pos_m,
                           double focus_alt_m,
                           SimJobSystem *jobs);

/* Draws local curved spherical terrain clipmap in vp_local (zNear = 0.25m, zero near-plane clipping) */
void craft_vk_draw_terrain(const CraftVk *c,
                           VkCommandBuffer cmd,
                           uint32_t frame_idx,
                           const SimSolarSystem *sys,
                           Vec3d cam_pos_m,
                           const Mat4f *vp_local,
                           Vec3d sun_pos_m,
                           float time_s);

bool craft_vk_sync_scatter(CraftVk *c,
                           uint32_t frame_idx,
                           const SimWorld *world,
                           int32_t body_idx,
                           Vec3d focus_pos_m,
                           double focus_alt_m);

void craft_vk_draw_scatter(const CraftVk *c,
                           VkCommandBuffer cmd,
                           uint32_t frame_idx,
                           const SimSolarSystem *sys,
                           Vec3d cam_pos_m,
                           const Mat4f *vp_local,
                           Vec3d sun_pos_m,
                           bool run_shadows,
                           float time_s);

/* Draws charred 3D impact craters recorded in world->sites[] with cooling glowing embers */
void craft_vk_draw_craters(const CraftVk *c,
                           VkCommandBuffer cmd,
                           uint32_t frame_idx,
                           const SimWorld *world,
                           Vec3d cam_pos_m,
                           const Mat4f *vp_local,
                           Vec3d sun_pos_m,
                           float time_s);

/* Evaluates brightest active explosion fireball flash for additive optical Bloom lighting */
bool craft_vk_find_explosion_flash(const SimWorld *world,
                                   Vec3d cam_pos_m,
                                   Vec3d *out_world_pos_m,
                                   float *out_intensity,
                                   float *out_radius_m);

/* Draws depth-tested 3D billboard particles (thick black smoke first, then fireball/sparks/pyro/RCS) */
void craft_vk_draw_particles(const CraftVk *c,
                             VkCommandBuffer cmd,
                             uint32_t frame_idx,
                             const Mat4f *vp_local);

/* Lazily uploads static Orion capsule VBO once + streams dynamic controls & emissives for frame_idx */
bool craft_vk_sync_iva(CraftVk *c, uint32_t frame_idx, const SimIvaState *iva);

/* Draws static Orion interior + animated dynamic controls + glowing DU/annunciator emissives */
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
                       float time_s);

void craft_vk_shutdown(CraftVk *c);

#endif /* CRAFT_VK_H */
