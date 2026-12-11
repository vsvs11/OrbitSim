#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"
#include "sim_jobs.h"
#include "sim_world.h"
#include "sim_interact.h"
#include "sim_gnc.h"
#include "sim_mods.h"
#include "sim_vab.h"
#include "sim_audio.h"
#include "sim_replay.h"
#include "sim_menu.h"
#include "sim_iva.h"
#include "sim_touch.h"
#include "craft_vk.h"
#include "sim_hud_vk.h"

#include <SDL2/SDL.h>
#include <SDL2/SDL_vulkan.h>
#include <vulkan/vulkan.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef __ANDROID__
#include <android/log.h>
#include <sys/stat.h>
#include <unistd.h>
#undef SIM_SHADER_DIR
#define SIM_SHADER_DIR "./shaders"
#endif

#ifndef SIM_SHADER_DIR
#define SIM_SHADER_DIR "./shaders"
#endif

#define MAX_FRAMES_IN_FLIGHT 2

#define VK_CHECK(expr)                                                           \
    do {                                                                         \
        VkResult vk_res__ = (expr);                                              \
        if (vk_res__ != VK_SUCCESS) {                                            \
            fprintf(stderr, "[Vulkan ERROR] %s failed with VkResult=%d at %s:%d\n", \
                    #expr, (int)vk_res__, __FILE__, __LINE__);                   \
            return false;                                                        \
        }                                                                        \
    } while (0)

typedef struct {
    VkBuffer buffer;
    VkDeviceMemory memory;
    VkDeviceSize size;
} GpuBuffer;

typedef struct {
    GpuBuffer vb;
    GpuBuffer ib;
    uint32_t index_count;
} GpuMesh;

typedef struct {
    VkImage image;
    VkDeviceMemory memory;
    VkImageView view;
    uint32_t mip_levels;
} GpuTexture;

typedef struct {
    SDL_Window *window;
    VkInstance instance;
    VkSurfaceKHR surface;
    VkPhysicalDevice phys_device;
    VkDevice device;
    char gpu_name[256];

    bool anisotropy_supported;
    float max_anisotropy;
    bool mip_blit_supported;

    uint32_t graphics_family;
    uint32_t present_family;
    VkQueue graphics_queue;
    VkQueue present_queue;

    VkSwapchainKHR swapchain;
    VkFormat swapchain_format;
    VkExtent2D swapchain_extent;
    uint32_t image_count;
    VkImage *swapchain_images;
    VkImageView *swapchain_views;

    VkFormat depth_format;
    VkImage depth_image;
    VkDeviceMemory depth_memory;
    VkImageView depth_view;

    VkRenderPass render_pass;          /* Final Swapchain Composite + Crisp HUD Pass (no depth) */
    VkFramebuffer *framebuffers;

    /* v8.0 NextGen 16-bit HDR Offscreen + Dual-Kawase Bloom + AgX Filmic Pipeline */
    VkFormat hdr_format;               /* VK_FORMAT_R16G16B16A16_SFLOAT */
    VkRenderPass hdr_render_pass;      /* Full-res Linear HDR 3D Scene + Depth */
    VkRenderPass bloom_render_pass;    /* 1/4 & 1/8-res HDR Bloom Ping-Pong */
    VkExtent2D bloom_a_extent;
    VkExtent2D bloom_b_extent;
    VkImage hdr_image[MAX_FRAMES_IN_FLIGHT];
    VkDeviceMemory hdr_mem[MAX_FRAMES_IN_FLIGHT];
    VkImageView hdr_view[MAX_FRAMES_IN_FLIGHT];
    VkFramebuffer hdr_fb[MAX_FRAMES_IN_FLIGHT];
    VkImage bloom_a_image[MAX_FRAMES_IN_FLIGHT];
    VkDeviceMemory bloom_a_mem[MAX_FRAMES_IN_FLIGHT];
    VkImageView bloom_a_view[MAX_FRAMES_IN_FLIGHT];
    VkFramebuffer bloom_a_fb[MAX_FRAMES_IN_FLIGHT];
    VkImage bloom_b_image[MAX_FRAMES_IN_FLIGHT];
    VkDeviceMemory bloom_b_mem[MAX_FRAMES_IN_FLIGHT];
    VkImageView bloom_b_view[MAX_FRAMES_IN_FLIGHT];
    VkFramebuffer bloom_b_fb[MAX_FRAMES_IN_FLIGHT];
    VkSampler post_sampler;
    VkDescriptorSetLayout post_bloom_desc_layout;
    VkDescriptorSetLayout post_comp_desc_layout;
    VkDescriptorPool post_desc_pool;
    VkDescriptorSet post_extract_ds[MAX_FRAMES_IN_FLIGHT];
    VkDescriptorSet post_down_ds[MAX_FRAMES_IN_FLIGHT];
    VkDescriptorSet post_up_ds[MAX_FRAMES_IN_FLIGHT];
    VkDescriptorSet post_comp_ds[MAX_FRAMES_IN_FLIGHT];
    VkPipelineLayout post_bloom_pipe_layout;
    VkPipelineLayout post_comp_pipe_layout;
    VkPipeline pipeline_post_bloom;
    VkPipeline pipeline_post_comp;
    bool bloom_ready[MAX_FRAMES_IN_FLIGHT];

    VkDescriptorSetLayout planet_desc_layout;
    VkDescriptorPool planet_desc_pool;
    VkDescriptorSet body_desc_sets[SIM_BODY_COUNT];
    VkSampler planet_sampler;
    VkSampler detail_sampler;

    VkPipelineLayout sky_pipe_layout;
    VkPipelineLayout planet_pipe_layout;
    VkPipelineLayout atmo_pipe_layout;
    VkPipelineLayout unlit_pipe_layout;
    VkPipelineLayout plume_pipe_layout;

    VkPipeline pipeline_sky;
    VkPipeline pipeline_planet;
    VkPipeline pipeline_clouds;
    VkPipeline pipeline_clouds_inner;
    VkPipeline pipeline_atmo;
    VkPipeline pipeline_unlit_solid;
    VkPipeline pipeline_unlit_lines;
    VkPipeline pipeline_plume;

    VkCommandPool cmd_pool;
    VkCommandBuffer cmd_buffers[MAX_FRAMES_IN_FLIGHT];

    VkSemaphore image_available[MAX_FRAMES_IN_FLIGHT];
    VkSemaphore *render_finished;
    VkFence in_flight[MAX_FRAMES_IN_FLIGHT];
    uint32_t current_frame;
    bool framebuffer_resized;
    bool surface_paused;
    bool need_surface_rebuild;
    bool app_terminating;
    SDL_mutex *render_mutex;

    /* Stage 4.5B: 3 pre-generated static Planet LODs + 2 Atmosphere LODs */
    GpuMesh planet_lod[3]; /* LOD0: 64x32, LOD1: 32x16, LOD2: 16x8 */
    GpuMesh atmo_lod[2];   /* LOD0: 48x24, LOD1: 24x12 */
    GpuMesh orbit_meshes[SIM_BODY_COUNT];
    GpuMesh saturn_rings_mesh;
    GpuMesh beacon_mesh;

    SimJobSystem jobs;
    CraftVk craft;
    SimHudVk hud;
    GpuMesh plume_mesh;
    GpuMesh reentry_mesh;
    GpuBuffer traj_vb[MAX_FRAMES_IN_FLIGHT];
    GpuBuffer preview_vb[MAX_FRAMES_IN_FLIGHT];
    GpuBuffer vab_overlay_vb[MAX_FRAMES_IN_FLIGHT];

    GpuTexture body_albedo[SIM_BODY_COUNT];
    GpuTexture body_detail[SIM_BODY_COUNT];
    GpuTexture detail_rock_tex;
    GpuTexture detail_earth_tex;
    SimAtmoConfig body_atmo[SIM_BODY_COUNT];
} VkApp;

typedef struct {
    int32_t focus_body;
    int32_t pad_body;
    bool show_orbits;
    bool show_beacons;
    bool show_atmosphere;
    bool show_clouds_lights;
    bool enable_bump;
    bool enable_detail;
    bool enable_shadows;
    bool enable_bloom;
    bool low_ambient;
    bool visual_scale_mode;
    bool map_view_active;
    bool show_hud;
    bool show_help;
    bool mobile_layout;
    bool main_sb_active;
    double real_time_s;
    double fps;
    int32_t last_visible_bodies;
    int32_t last_culled_bodies;
    int32_t last_soi_lod;
    int32_t world_slot_idx;

    /* Cached render matrices for exact mouse click raycasting */
    Vec3d last_cam_pos_m;
    Mat4f last_view_mat;
    Mat4f last_vp_macro;
    Mat4f last_vp_local;
    double last_render_scale;
    double last_fov_rad;

    /* Last active focus anchor so camera stays smoothly on explosion/crater when active craft is deleted */
    int32_t last_soi_body;
    Vec3d last_focus_pos_m;
    double last_focus_alt_m;
    float cur_exposure;
} SimViewState;

typedef struct {
    int32_t body_idx;
    double dist_m;
} BodySortEntry;

typedef struct {
    const SimSolarSystem *sys;
    const SimModManager *mods;
    SimPlanetTextures *planets;
    SimDetailTexture *det_rock;
    SimDetailTexture *det_earth;
    atomic_int failed;
} AssetGenBatch;

static void asset_gen_range_fn(uint32_t start, uint32_t end, uint32_t tid, void *ud) {
    (void)tid;
    AssetGenBatch *b = (AssetGenBatch *)ud;
    for (uint32_t item = start; item < end; ++item) {
        if (item < (uint32_t)SIM_BODY_COUNT) {
            int id = (int)item;
            bool is_uhd = (id == SIM_BODY_EARTH || id == SIM_BODY_MOON || id == SIM_BODY_MARS);
            bool is_hd  = (id == SIM_BODY_JUPITER || id == SIM_BODY_SATURN);
            uint32_t w = is_uhd ? 2048U : (is_hd ? 1024U : 512U);
            uint32_t h = is_uhd ? 1024U : (is_hd ? 512U  : 256U);
            if (!sim_generate_planet_textures(&b->planets[id], (SimBodyId)id,
                                              b->sys->bodies[id].surface_type, w, h)) {
                atomic_store_explicit(&b->failed, 1, memory_order_relaxed);
            } else if (b->mods) {
                sim_mods_apply_planet_textures(b->mods, (SimBodyId)id,
                                               b->sys->bodies[id].name, &b->planets[id]);
            }
        } else if (item == (uint32_t)SIM_BODY_COUNT) {
            if (!sim_generate_detail_texture(b->det_rock, 512, true)) {
                atomic_store_explicit(&b->failed, 1, memory_order_relaxed);
            }
        } else if (item == (uint32_t)SIM_BODY_COUNT + 1U) {
            if (!sim_generate_detail_texture(b->det_earth, 512, false)) {
                atomic_store_explicit(&b->failed, 1, memory_order_relaxed);
            }
        }
    }
}

static float planet_shader_surface_mode(SimBodyId id) {
    switch (id) {
    case SIM_BODY_SUN:
        return 1.0f;
    case SIM_BODY_EARTH:
        return -1.0f;
    case SIM_BODY_IO:
        return 0.25f;
    case SIM_BODY_SATURN:
        return -0.35f; /* Gas giant + real banded ring shadow cast onto Saturn's globe! */
    case SIM_BODY_VENUS:
    case SIM_BODY_JUPITER:
    case SIM_BODY_URANUS:
    case SIM_BODY_NEPTUNE:
        return -0.25f; /* Smooth atmosphere/cloud bands without rock micro-craters */
    default:
        return 0.0f;   /* Moon, Mars, Mercury, Phobos, Io, Europa -> sharp rock/crater detail */
    }
}

#ifdef __ANDROID__
static bool android_copy_rw_asset(const char *asset_rel, const char *dst_path) {
    SDL_RWops *rw = SDL_RWFromFile(asset_rel, "rb");
    if (!rw) return false;
    Sint64 sz = SDL_RWsize(rw);
    if (sz <= 0 || sz > 64 * 1024 * 1024) {
        SDL_RWclose(rw);
        return false;
    }
    uint8_t *buf = (uint8_t *)malloc((size_t)sz);
    if (!buf) {
        SDL_RWclose(rw);
        return false;
    }
    size_t got = SDL_RWread(rw, buf, 1, (size_t)sz);
    SDL_RWclose(rw);
    if (got != (size_t)sz) {
        free(buf);
        return false;
    }
    FILE *out = fopen(dst_path, "wb");
    if (!out) {
        free(buf);
        return false;
    }
    bool ok = (fwrite(buf, 1, (size_t)sz, out) == (size_t)sz);
    fclose(out);
    free(buf);
    return ok;
}

/* Extracts compiled SPIR-V shaders & WAV audio from APK assets into writable internal storage
 * and chdir()s there so all relative fopen/mkdir paths (shaders, worlds, crafts, sounds) work 1:1. */
static void android_prepare_storage_and_assets(void) {
    const char *base = SDL_AndroidGetInternalStoragePath();
    if (!base || !base[0]) return;
    if (chdir(base) != 0) {
        __android_log_print(ANDROID_LOG_WARN, "OrbitSim", "chdir(%s) failed", base);
        return;
    }
    mkdir("shaders", 0755);
    mkdir("assets", 0755);
    mkdir("assets/sounds", 0755);
    mkdir("worlds", 0755);
    mkdir("crafts", 0755);
    mkdir("mods", 0755);
    mkdir("texturepacks", 0755);

    /* Refresh extracted assets whenever asset stamp version changes */
    const char *stamp_file = ".orbitsim_assets_v080";
    struct stat st_chk;
    bool need_extract = (stat(stamp_file, &st_chk) != 0);

    static const char *SPV_LIST[] = {
        "shadow.vert.spv",
        "sky.vert.spv",      "sky.frag.spv",
        "planet.vert.spv",   "planet.frag.spv",
        "clouds.vert.spv",   "clouds.frag.spv",
        "atmo.vert.spv",     "atmo.frag.spv",
        "vessel.vert.spv",   "vessel.frag.spv",
        "terrain.vert.spv",  "terrain.frag.spv",
        "plume.vert.spv",    "plume.frag.spv",
        "unlit.vert.spv",    "unlit.frag.spv",
        "hud.vert.spv",      "hud.frag.spv",
        "hud_gpu.vert.spv",  "hud_gpu.frag.spv",
        "navball.vert.spv",  "navball.frag.spv",
        "bloom.vert.spv",    "bloom.frag.spv",
        "post.vert.spv",     "post_bloom.frag.spv",
        "post_composite.frag.spv"
    };
    static const char *WAV_LIST[] = {
        "engine_roar.wav",
        "wind_maxq.wav",
        "rcs_hiss.wav",
        "pyro_stage.wav",
        "chute_open.wav",
        "explosion.wav",
        "tinnitus.wav",
        "crash_music.wav",
        "ambient_space.wav",
        "ui_click.wav"
    };

    if (need_extract) {
        int spv_ok = 0, wav_ok = 0;
        for (size_t i = 0; i < sizeof(SPV_LIST) / sizeof(SPV_LIST[0]); ++i) {
            char src[128], dst[128];
            snprintf(src, sizeof(src), "shaders/%s", SPV_LIST[i]);
            snprintf(dst, sizeof(dst), "./shaders/%s", SPV_LIST[i]);
            if (android_copy_rw_asset(src, dst)) spv_ok++;
        }
        for (size_t i = 0; i < sizeof(WAV_LIST) / sizeof(WAV_LIST[0]); ++i) {
            char src[128], dst[128];
            snprintf(src, sizeof(src), "sounds/%s", WAV_LIST[i]);
            snprintf(dst, sizeof(dst), "./assets/sounds/%s", WAV_LIST[i]);
            if (android_copy_rw_asset(src, dst)) wav_ok++;
        }
        if (spv_ok >= 26) {
            FILE *sf = fopen(stamp_file, "wb");
            if (sf) { fputs("8.0.0\n", sf); fclose(sf); }
        }
        __android_log_print(ANDROID_LOG_INFO, "OrbitSim",
                            "Extracted Android assets to %s (SPV=%d/28, WAV=%d/10)",
                            base, spv_ok, wav_ok);
    }
}
#endif

static void scale_mouse_to_drawable(SDL_Window *win, VkExtent2D ext, int wx, int wy,
                                    int *out_x, int *out_y) {
    int win_w = 0, win_h = 0;
    SDL_GetWindowSize(win, &win_w, &win_h);
    if (win_w > 0 && win_h > 0 && ext.width > 0 && ext.height > 0 &&
        ((uint32_t)win_w != ext.width || (uint32_t)win_h != ext.height)) {
        *out_x = (int)((double)wx * (double)ext.width  / (double)win_w);
        *out_y = (int)((double)wy * (double)ext.height / (double)win_h);
    } else {
        *out_x = wx;
        *out_y = wy;
    }
}

static uint8_t *read_binary_file(const char *path, size_t *out_size) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return NULL;
    }
    long sz = ftell(f);
    if (sz <= 0) {
        fclose(f);
        return NULL;
    }
    rewind(f);
    uint8_t *buf = (uint8_t *)malloc((size_t)sz);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf);
        fclose(f);
        return NULL;
    }
    fclose(f);
    *out_size = (size_t)sz;
    return buf;
}

static uint8_t *load_shader_spv(const char *filename, size_t *out_size) {
    const char *prefixes[] = {
        SIM_SHADER_DIR,
        "./shaders",
        "./build/shaders"
    };
    char full_path[512];
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); ++i) {
        snprintf(full_path, sizeof(full_path), "%s/%s", prefixes[i], filename);
        uint8_t *data = read_binary_file(full_path, out_size);
        if (data) return data;
    }
    fprintf(stderr, "[ERROR] Failed to locate compiled SPIR-V shader: %s\n", filename);
    return NULL;
}

static uint32_t find_memory_type(VkPhysicalDevice phys, uint32_t type_filter, VkMemoryPropertyFlags props) {
    VkPhysicalDeviceMemoryProperties mem_props;
    vkGetPhysicalDeviceMemoryProperties(phys, &mem_props);
    for (uint32_t i = 0; i < mem_props.memoryTypeCount; ++i) {
        if ((type_filter & (1U << i)) && ((mem_props.memoryTypes[i].propertyFlags & props) == props)) {
            return i;
        }
    }
    return UINT32_MAX;
}

static bool create_gpu_buffer(VkApp *app, VkDeviceSize size, VkBufferUsageFlags usage,
                              VkMemoryPropertyFlags mem_props, const void *initial_data, GpuBuffer *out_buf) {
    VkBufferCreateInfo bci = {0};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = size;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VK_CHECK(vkCreateBuffer(app->device, &bci, NULL, &out_buf->buffer));

    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(app->device, out_buf->buffer, &req);

    uint32_t mem_type = find_memory_type(app->phys_device, req.memoryTypeBits, mem_props);
    if (mem_type == UINT32_MAX) {
        fprintf(stderr, "[Vulkan ERROR] No compatible memory type found for buffer\n");
        return false;
    }

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mem_type;
    VK_CHECK(vkAllocateMemory(app->device, &mai, NULL, &out_buf->memory));
    VK_CHECK(vkBindBufferMemory(app->device, out_buf->buffer, out_buf->memory, 0));
    out_buf->size = size;

    if (initial_data) {
        void *mapped = NULL;
        VK_CHECK(vkMapMemory(app->device, out_buf->memory, 0, size, 0, &mapped));
        memcpy(mapped, initial_data, (size_t)size);
        vkUnmapMemory(app->device, out_buf->memory);
    }
    return true;
}

static bool update_gpu_buffer(VkApp *app, GpuBuffer *buf, const void *data, VkDeviceSize bytes) {
    if (bytes == 0 || bytes > buf->size) return true;
    void *mapped = NULL;
    VK_CHECK(vkMapMemory(app->device, buf->memory, 0, bytes, 0, &mapped));
    memcpy(mapped, data, (size_t)bytes);
    vkUnmapMemory(app->device, buf->memory);
    return true;
}

static void destroy_gpu_buffer(VkApp *app, GpuBuffer *buf) {
    if (buf->buffer) vkDestroyBuffer(app->device, buf->buffer, NULL);
    if (buf->memory) vkFreeMemory(app->device, buf->memory, NULL);
    memset(buf, 0, sizeof(*buf));
}

static bool upload_mesh_raw(VkApp *app, const void *verts, VkDeviceSize vb_size,
                            const uint32_t *indices, uint32_t index_count, GpuMesh *out_gpu) {
    VkMemoryPropertyFlags flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    VkDeviceSize ib_size = (VkDeviceSize)index_count * sizeof(uint32_t);
    if (!create_gpu_buffer(app, vb_size, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, flags, verts, &out_gpu->vb)) {
        return false;
    }
    if (!create_gpu_buffer(app, ib_size, VK_BUFFER_USAGE_INDEX_BUFFER_BIT, flags, indices, &out_gpu->ib)) {
        destroy_gpu_buffer(app, &out_gpu->vb);
        return false;
    }
    out_gpu->index_count = index_count;
    return true;
}

static bool upload_mesh(VkApp *app, const SimMesh *mesh, GpuMesh *out_gpu) {
    return upload_mesh_raw(app, mesh->vertices,
                           (VkDeviceSize)mesh->vertex_count * sizeof(SimVertex),
                           mesh->indices, mesh->index_count, out_gpu);
}

static bool upload_tex_mesh(VkApp *app, const SimTexMesh *mesh, GpuMesh *out_gpu) {
    return upload_mesh_raw(app, mesh->vertices,
                           (VkDeviceSize)mesh->vertex_count * sizeof(SimTexVertex),
                           mesh->indices, mesh->index_count, out_gpu);
}

static void destroy_gpu_mesh(VkApp *app, GpuMesh *mesh) {
    destroy_gpu_buffer(app, &mesh->vb);
    destroy_gpu_buffer(app, &mesh->ib);
    mesh->index_count = 0;
}

static void destroy_gpu_texture(VkApp *app, GpuTexture *tex) {
    if (tex->view) vkDestroyImageView(app->device, tex->view, NULL);
    if (tex->image) vkDestroyImage(app->device, tex->image, NULL);
    if (tex->memory) vkFreeMemory(app->device, tex->memory, NULL);
    memset(tex, 0, sizeof(*tex));
}

/* Uploads RGBA8 texture to DEVICE_LOCAL memory and generates full hardware Mipmap chain via vkCmdBlitImage */
static bool upload_rgba_texture(VkApp *app, uint32_t width, uint32_t height,
                                const uint8_t *rgba_pixels, bool gen_mips, GpuTexture *out_tex) {
    VkDeviceSize img_bytes = (VkDeviceSize)width * (VkDeviceSize)height * 4;
    GpuBuffer staging = {0};
    if (!create_gpu_buffer(app, img_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                           VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                           rgba_pixels, &staging)) {
        return false;
    }

    uint32_t max_dim = (width > height) ? width : height;
    uint32_t mip_levels = 1;
    if (gen_mips && app->mip_blit_supported && max_dim > 1) {
        mip_levels = (uint32_t)floor(log2((double)max_dim)) + 1U;
    }

    VkImageCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = VK_FORMAT_R8G8B8A8_UNORM;
    ici.extent.width = width;
    ici.extent.height = height;
    ici.extent.depth = 1;
    ici.mipLevels = mip_levels;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                ((mip_levels > 1) ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0U);
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    if (vkCreateImage(app->device, &ici, NULL, &out_tex->image) != VK_SUCCESS) {
        destroy_gpu_buffer(app, &staging);
        return false;
    }

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(app->device, out_tex->image, &req);
    uint32_t mem_type = find_memory_type(app->phys_device, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mem_type == UINT32_MAX) {
        destroy_gpu_buffer(app, &staging);
        destroy_gpu_texture(app, out_tex);
        return false;
    }

    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mem_type;
    if (vkAllocateMemory(app->device, &mai, NULL, &out_tex->memory) != VK_SUCCESS ||
        vkBindImageMemory(app->device, out_tex->image, out_tex->memory, 0) != VK_SUCCESS) {
        destroy_gpu_buffer(app, &staging);
        destroy_gpu_texture(app, out_tex);
        return false;
    }

    VkCommandBufferAllocateInfo cbai = {0};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = app->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;

    VkCommandBuffer cmd = VK_NULL_HANDLE;
    if (vkAllocateCommandBuffers(app->device, &cbai, &cmd) != VK_SUCCESS) {
        destroy_gpu_buffer(app, &staging);
        destroy_gpu_texture(app, out_tex);
        return false;
    }

    VkCommandBufferBeginInfo cbi = {0};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &cbi);

    /* Transition all mip levels UNDEFINED -> TRANSFER_DST_OPTIMAL */
    VkImageMemoryBarrier barrier = {0};
    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = out_tex->image;
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    barrier.subresourceRange.baseMipLevel = 0;
    barrier.subresourceRange.levelCount = mip_levels;
    barrier.subresourceRange.layerCount = 1;
    barrier.srcAccessMask = 0;
    barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0, 0, NULL, 0, NULL, 1, &barrier);

    /* Copy base level 0 from staging buffer */
    VkBufferImageCopy region = {0};
    region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    region.imageSubresource.mipLevel = 0;
    region.imageSubresource.layerCount = 1;
    region.imageExtent.width = width;
    region.imageExtent.height = height;
    region.imageExtent.depth = 1;
    vkCmdCopyBufferToImage(cmd, staging.buffer, out_tex->image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

    /* Generate hardware mipmap chain on GPU */
    int32_t mip_w = (int32_t)width;
    int32_t mip_h = (int32_t)height;
    barrier.subresourceRange.levelCount = 1;

    for (uint32_t i = 1; i < mip_levels; ++i) {
        barrier.subresourceRange.baseMipLevel = i - 1;
        barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             0, 0, NULL, 0, NULL, 1, &barrier);

        int32_t next_w = (mip_w > 1) ? (mip_w / 2) : 1;
        int32_t next_h = (mip_h > 1) ? (mip_h / 2) : 1;

        VkImageBlit blit = {0};
        blit.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        blit.srcSubresource.mipLevel = i - 1;
        blit.srcSubresource.layerCount = 1;
        blit.srcOffsets[1].x = mip_w;
        blit.srcOffsets[1].y = mip_h;
        blit.srcOffsets[1].z = 1;

        blit.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        blit.dstSubresource.mipLevel = i;
        blit.dstSubresource.layerCount = 1;
        blit.dstOffsets[1].x = next_w;
        blit.dstOffsets[1].y = next_h;
        blit.dstOffsets[1].z = 1;

        vkCmdBlitImage(cmd,
                       out_tex->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                       out_tex->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                       1, &blit, VK_FILTER_LINEAR);

        barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0, 0, NULL, 0, NULL, 1, &barrier);

        mip_w = next_w;
        mip_h = next_h;
    }

    /* Transition final mip level to SHADER_READ_ONLY_OPTIMAL */
    barrier.subresourceRange.baseMipLevel = mip_levels - 1;
    barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                         0, 0, NULL, 0, NULL, 1, &barrier);

    vkEndCommandBuffer(cmd);

    VkSubmitInfo si = {0};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    VkResult sub_res = vkQueueSubmit(app->graphics_queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(app->graphics_queue);
    vkFreeCommandBuffers(app->device, app->cmd_pool, 1, &cmd);
    destroy_gpu_buffer(app, &staging);

    if (sub_res != VK_SUCCESS) {
        destroy_gpu_texture(app, out_tex);
        return false;
    }

    out_tex->mip_levels = mip_levels;
    VkImageViewCreateInfo vci = {0};
    vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vci.image = out_tex->image;
    vci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vci.format = VK_FORMAT_R8G8B8A8_UNORM;
    vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    vci.subresourceRange.baseMipLevel = 0;
    vci.subresourceRange.levelCount = mip_levels;
    vci.subresourceRange.layerCount = 1;
    VK_CHECK(vkCreateImageView(app->device, &vci, NULL, &out_tex->view));
    return true;
}

static bool pick_physical_device(VkApp *app) {
    uint32_t dev_count = 0;
    VK_CHECK(vkEnumeratePhysicalDevices(app->instance, &dev_count, NULL));
    if (dev_count == 0) {
        fprintf(stderr, "[Vulkan ERROR] No Vulkan physical devices found\n");
        return false;
    }

    VkPhysicalDevice *devs = (VkPhysicalDevice *)calloc(dev_count, sizeof(VkPhysicalDevice));
    VK_CHECK(vkEnumeratePhysicalDevices(app->instance, &dev_count, devs));

    bool found = false;
    for (uint32_t d = 0; d < dev_count; ++d) {
        uint32_t qf_count = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(devs[d], &qf_count, NULL);
        if (qf_count == 0) continue;

        VkQueueFamilyProperties *qfs = (VkQueueFamilyProperties *)calloc(qf_count, sizeof(VkQueueFamilyProperties));
        vkGetPhysicalDeviceQueueFamilyProperties(devs[d], &qf_count, qfs);

        uint32_t gfx = UINT32_MAX;
        uint32_t pres = UINT32_MAX;
        for (uint32_t i = 0; i < qf_count; ++i) {
            if ((qfs[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) && gfx == UINT32_MAX) {
                gfx = i;
            }
            VkBool32 present_support = VK_FALSE;
            vkGetPhysicalDeviceSurfaceSupportKHR(devs[d], i, app->surface, &present_support);
            if (present_support && pres == UINT32_MAX) {
                pres = i;
            }
            if ((qfs[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) && present_support) {
                gfx = i;
                pres = i;
                break;
            }
        }
        free(qfs);

        if (gfx == UINT32_MAX || pres == UINT32_MAX) continue;

        uint32_t ext_count = 0;
        vkEnumerateDeviceExtensionProperties(devs[d], NULL, &ext_count, NULL);
        VkExtensionProperties *exts = (VkExtensionProperties *)calloc(ext_count, sizeof(VkExtensionProperties));
        vkEnumerateDeviceExtensionProperties(devs[d], NULL, &ext_count, exts);
        bool has_swapchain = false;
        for (uint32_t i = 0; i < ext_count; ++i) {
            if (strcmp(exts[i].extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0) {
                has_swapchain = true;
                break;
            }
        }
        free(exts);
        if (!has_swapchain) continue;

        uint32_t fmt_count = 0, pm_count = 0;
        vkGetPhysicalDeviceSurfaceFormatsKHR(devs[d], app->surface, &fmt_count, NULL);
        vkGetPhysicalDeviceSurfacePresentModesKHR(devs[d], app->surface, &pm_count, NULL);
        if (fmt_count == 0 || pm_count == 0) continue;

        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(devs[d], &props);
        VkPhysicalDeviceFeatures feats;
        vkGetPhysicalDeviceFeatures(devs[d], &feats);
        VkFormatProperties rgba_props;
        vkGetPhysicalDeviceFormatProperties(devs[d], VK_FORMAT_R8G8B8A8_UNORM, &rgba_props);

        const VkFormatFeatureFlags mip_req =
            VK_FORMAT_FEATURE_BLIT_SRC_BIT |
            VK_FORMAT_FEATURE_BLIT_DST_BIT |
            VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;

        app->phys_device = devs[d];
        app->graphics_family = gfx;
        app->present_family = pres;
        app->anisotropy_supported = (feats.samplerAnisotropy == VK_TRUE);
#ifdef __ANDROID__
        const float aniso_cap = 2.0f;
#else
        const float aniso_cap = 4.0f;
#endif
        app->max_anisotropy = app->anisotropy_supported
                                  ? fminf(aniso_cap, props.limits.maxSamplerAnisotropy)
                                  : 1.0f;
        app->mip_blit_supported = ((rgba_props.optimalTilingFeatures & mip_req) == mip_req);

        snprintf(app->gpu_name, sizeof(app->gpu_name), "%s", props.deviceName);
        fprintf(stdout, "[OrbitSim] GPU: %s (Vulkan %u.%u.%u | Aniso: %.0fx | MipBlit: %s)\n",
                props.deviceName,
                VK_VERSION_MAJOR(props.apiVersion),
                VK_VERSION_MINOR(props.apiVersion),
                VK_VERSION_PATCH(props.apiVersion),
                app->max_anisotropy,
                app->mip_blit_supported ? "YES" : "NO");
        found = true;
        break;
    }

    free(devs);
    if (!found) {
        fprintf(stderr, "[Vulkan ERROR] No suitable Vulkan GPU with swapchain support found\n");
    }
    return found;
}

static VkFormat choose_depth_format(VkPhysicalDevice phys) {
    const VkFormat candidates[] = {
        VK_FORMAT_D32_SFLOAT,
        VK_FORMAT_D24_UNORM_S8_UINT,
        VK_FORMAT_D16_UNORM
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        VkFormatProperties props;
        vkGetPhysicalDeviceFormatProperties(phys, candidates[i], &props);
        if ((props.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) != 0) {
            return candidates[i];
        }
    }
    return VK_FORMAT_D32_SFLOAT;
}

static bool create_logical_device(VkApp *app) {
    float priority = 1.0f;
    VkDeviceQueueCreateInfo qcis[2];
    uint32_t qci_count = 0;

    memset(qcis, 0, sizeof(qcis));
    qcis[qci_count].sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    qcis[qci_count].queueFamilyIndex = app->graphics_family;
    qcis[qci_count].queueCount = 1;
    qcis[qci_count].pQueuePriorities = &priority;
    qci_count++;

    if (app->present_family != app->graphics_family) {
        qcis[qci_count].sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        qcis[qci_count].queueFamilyIndex = app->present_family;
        qcis[qci_count].queueCount = 1;
        qcis[qci_count].pQueuePriorities = &priority;
        qci_count++;
    }

    const char *dev_exts[] = { VK_KHR_SWAPCHAIN_EXTENSION_NAME };
    VkPhysicalDeviceFeatures features = {0};
    if (app->anisotropy_supported) {
        features.samplerAnisotropy = VK_TRUE;
    }

    VkDeviceCreateInfo dci = {0};
    dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    dci.queueCreateInfoCount = qci_count;
    dci.pQueueCreateInfos = qcis;
    dci.enabledExtensionCount = 1;
    dci.ppEnabledExtensionNames = dev_exts;
    dci.pEnabledFeatures = &features;

    VK_CHECK(vkCreateDevice(app->phys_device, &dci, NULL, &app->device));
    vkGetDeviceQueue(app->device, app->graphics_family, 0, &app->graphics_queue);
    vkGetDeviceQueue(app->device, app->present_family, 0, &app->present_queue);
    return true;
}

typedef struct {
    float params[4];
} SimPostBloomPush;

typedef struct {
    float params[4];
    float extra[4];
} SimPostCompPush;

static bool create_hdr_target(VkApp *app, uint32_t w, uint32_t h, VkFormat fmt,
                              VkImage *out_img, VkDeviceMemory *out_mem, VkImageView *out_view) {
    VkImageCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = fmt;
    ici.extent.width = (w > 0U) ? w : 1U;
    ici.extent.height = (h > 0U) ? h : 1U;
    ici.extent.depth = 1;
    ici.mipLevels = 1;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    VK_CHECK(vkCreateImage(app->device, &ici, NULL, out_img));

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(app->device, *out_img, &req);
    uint32_t mem_idx = find_memory_type(app->phys_device, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mem_idx == UINT32_MAX) return false;
    VkMemoryAllocateInfo mai = {0};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mem_idx;
    VK_CHECK(vkAllocateMemory(app->device, &mai, NULL, out_mem));
    VK_CHECK(vkBindImageMemory(app->device, *out_img, *out_mem, 0));

    VkImageViewCreateInfo vci = {0};
    vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vci.image = *out_img;
    vci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vci.format = fmt;
    vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    vci.subresourceRange.levelCount = 1;
    vci.subresourceRange.layerCount = 1;
    VK_CHECK(vkCreateImageView(app->device, &vci, NULL, out_view));
    return true;
}

static void destroy_hdr_target(VkDevice dev, VkFramebuffer *fb, VkImageView *iv, VkImage *img, VkDeviceMemory *mem) {
    if (*fb)  { vkDestroyFramebuffer(dev, *fb, NULL); *fb  = VK_NULL_HANDLE; }
    if (*iv)  { vkDestroyImageView(dev, *iv, NULL);   *iv  = VK_NULL_HANDLE; }
    if (*img) { vkDestroyImage(dev, *img, NULL);      *img = VK_NULL_HANDLE; }
    if (*mem) { vkFreeMemory(dev, *mem, NULL);        *mem = VK_NULL_HANDLE; }
}

static void cleanup_swapchain(VkApp *app) {
    for (uint32_t i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        app->bloom_ready[i] = false;
        destroy_hdr_target(app->device, &app->hdr_fb[i],     &app->hdr_view[i],     &app->hdr_image[i],     &app->hdr_mem[i]);
        destroy_hdr_target(app->device, &app->bloom_a_fb[i], &app->bloom_a_view[i], &app->bloom_a_image[i], &app->bloom_a_mem[i]);
        destroy_hdr_target(app->device, &app->bloom_b_fb[i], &app->bloom_b_view[i], &app->bloom_b_image[i], &app->bloom_b_mem[i]);
    }
    if (app->depth_view) {
        vkDestroyImageView(app->device, app->depth_view, NULL);
        app->depth_view = VK_NULL_HANDLE;
    }
    if (app->depth_image) {
        vkDestroyImage(app->device, app->depth_image, NULL);
        app->depth_image = VK_NULL_HANDLE;
    }
    if (app->depth_memory) {
        vkFreeMemory(app->device, app->depth_memory, NULL);
        app->depth_memory = VK_NULL_HANDLE;
    }
    if (app->framebuffers) {
        for (uint32_t i = 0; i < app->image_count; ++i) {
            if (app->framebuffers[i]) vkDestroyFramebuffer(app->device, app->framebuffers[i], NULL);
        }
        free(app->framebuffers);
        app->framebuffers = NULL;
    }
    if (app->render_finished) {
        for (uint32_t i = 0; i < app->image_count; ++i) {
            if (app->render_finished[i]) vkDestroySemaphore(app->device, app->render_finished[i], NULL);
        }
        free(app->render_finished);
        app->render_finished = NULL;
    }
    if (app->swapchain_views) {
        for (uint32_t i = 0; i < app->image_count; ++i) {
            if (app->swapchain_views[i]) vkDestroyImageView(app->device, app->swapchain_views[i], NULL);
        }
        free(app->swapchain_views);
        app->swapchain_views = NULL;
    }
    free(app->swapchain_images);
    app->swapchain_images = NULL;

    if (app->swapchain) {
        vkDestroySwapchainKHR(app->device, app->swapchain, NULL);
        app->swapchain = VK_NULL_HANDLE;
    }
    app->image_count = 0;
}

static bool create_swapchain_and_targets(VkApp *app, bool create_render_pass_needed) {
    VkSurfaceCapabilitiesKHR caps;
    VK_CHECK(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(app->phys_device, app->surface, &caps));

    uint32_t fmt_count = 0;
    VK_CHECK(vkGetPhysicalDeviceSurfaceFormatsKHR(app->phys_device, app->surface, &fmt_count, NULL));
    VkSurfaceFormatKHR *fmts = (VkSurfaceFormatKHR *)calloc(fmt_count, sizeof(VkSurfaceFormatKHR));
    VK_CHECK(vkGetPhysicalDeviceSurfaceFormatsKHR(app->phys_device, app->surface, &fmt_count, fmts));

    VkSurfaceFormatKHR chosen_fmt = fmts[0];
    for (uint32_t i = 0; i < fmt_count; ++i) {
        if (fmts[i].format == VK_FORMAT_B8G8R8A8_SRGB &&
            fmts[i].colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
            chosen_fmt = fmts[i];
            break;
        }
    }
    if (chosen_fmt.format != VK_FORMAT_B8G8R8A8_SRGB) {
        for (uint32_t i = 0; i < fmt_count; ++i) {
            if (fmts[i].format == VK_FORMAT_R8G8B8A8_SRGB &&
                fmts[i].colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
                chosen_fmt = fmts[i];
                break;
            }
        }
    }
    free(fmts);

    uint32_t pm_count = 0;
    VK_CHECK(vkGetPhysicalDeviceSurfacePresentModesKHR(app->phys_device, app->surface, &pm_count, NULL));
    VkPresentModeKHR *pms = (VkPresentModeKHR *)calloc(pm_count, sizeof(VkPresentModeKHR));
    VK_CHECK(vkGetPhysicalDeviceSurfacePresentModesKHR(app->phys_device, app->surface, &pm_count, pms));

    VkPresentModeKHR present_mode = VK_PRESENT_MODE_FIFO_KHR;
    for (uint32_t i = 0; i < pm_count; ++i) {
        if (pms[i] == VK_PRESENT_MODE_MAILBOX_KHR) {
            present_mode = VK_PRESENT_MODE_MAILBOX_KHR;
            break;
        }
    }
    free(pms);

    VkExtent2D extent = caps.currentExtent;
    if (extent.width == UINT32_MAX) {
        int dw = 0, dh = 0;
        SDL_Vulkan_GetDrawableSize(app->window, &dw, &dh);
        uint32_t w = (dw > 0) ? (uint32_t)dw : 1;
        uint32_t h = (dh > 0) ? (uint32_t)dh : 1;
        if (w < caps.minImageExtent.width) w = caps.minImageExtent.width;
        if (w > caps.maxImageExtent.width) w = caps.maxImageExtent.width;
        if (h < caps.minImageExtent.height) h = caps.minImageExtent.height;
        if (h > caps.maxImageExtent.height) h = caps.maxImageExtent.height;
        extent.width = w;
        extent.height = h;
    }

    uint32_t img_count = caps.minImageCount + 1;
    if (caps.maxImageCount > 0 && img_count > caps.maxImageCount) {
        img_count = caps.maxImageCount;
    }

    VkCompositeAlphaFlagBitsKHR comp_alpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    if ((caps.supportedCompositeAlpha & comp_alpha) == 0) {
        const VkCompositeAlphaFlagBitsKHR fallbacks[] = {
            VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR
        };
        for (size_t i = 0; i < sizeof(fallbacks) / sizeof(fallbacks[0]); ++i) {
            if ((caps.supportedCompositeAlpha & fallbacks[i]) != 0) {
                comp_alpha = fallbacks[i];
                break;
            }
        }
    }

    uint32_t q_indices[2] = { app->graphics_family, app->present_family };
    VkSwapchainCreateInfoKHR sci = {0};
    sci.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    sci.surface = app->surface;
    sci.minImageCount = img_count;
    sci.imageFormat = chosen_fmt.format;
    sci.imageColorSpace = chosen_fmt.colorSpace;
    sci.imageExtent = extent;
    sci.imageArrayLayers = 1;
    sci.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    if (app->graphics_family != app->present_family) {
        sci.imageSharingMode = VK_SHARING_MODE_CONCURRENT;
        sci.queueFamilyIndexCount = 2;
        sci.pQueueFamilyIndices = q_indices;
    } else {
        sci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }
#ifdef __ANDROID__
    sci.preTransform = (caps.supportedTransforms & VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR)
                           ? VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR
                           : caps.currentTransform;
#else
    sci.preTransform = caps.currentTransform;
#endif
    sci.compositeAlpha = comp_alpha;
    sci.presentMode = present_mode;
    sci.clipped = VK_TRUE;

    VK_CHECK(vkCreateSwapchainKHR(app->device, &sci, NULL, &app->swapchain));
    app->swapchain_format = chosen_fmt.format;
    app->swapchain_extent = extent;

    VK_CHECK(vkGetSwapchainImagesKHR(app->device, app->swapchain, &app->image_count, NULL));
    app->swapchain_images = (VkImage *)calloc(app->image_count, sizeof(VkImage));
    VK_CHECK(vkGetSwapchainImagesKHR(app->device, app->swapchain, &app->image_count, app->swapchain_images));

    app->swapchain_views = (VkImageView *)calloc(app->image_count, sizeof(VkImageView));
    for (uint32_t i = 0; i < app->image_count; ++i) {
        VkImageViewCreateInfo vci = {0};
        vci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vci.image = app->swapchain_images[i];
        vci.viewType = VK_IMAGE_VIEW_TYPE_2D;
        vci.format = app->swapchain_format;
        vci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        vci.subresourceRange.levelCount = 1;
        vci.subresourceRange.layerCount = 1;
        VK_CHECK(vkCreateImageView(app->device, &vci, NULL, &app->swapchain_views[i]));
    }

    app->depth_format = choose_depth_format(app->phys_device);
    VkImageCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = app->depth_format;
    ici.extent.width = extent.width;
    ici.extent.height = extent.height;
    ici.extent.depth = 1;
    ici.mipLevels = 1;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    VK_CHECK(vkCreateImage(app->device, &ici, NULL, &app->depth_image));

    VkMemoryRequirements dreq;
    vkGetImageMemoryRequirements(app->device, app->depth_image, &dreq);
    uint32_t dmem = find_memory_type(app->phys_device, dreq.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (dmem == UINT32_MAX) return false;

    VkMemoryAllocateInfo dmai = {0};
    dmai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    dmai.allocationSize = dreq.size;
    dmai.memoryTypeIndex = dmem;
    VK_CHECK(vkAllocateMemory(app->device, &dmai, NULL, &app->depth_memory));
    VK_CHECK(vkBindImageMemory(app->device, app->depth_image, app->depth_memory, 0));

    VkImageViewCreateInfo dvci = {0};
    dvci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    dvci.image = app->depth_image;
    dvci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    dvci.format = app->depth_format;
    dvci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
    dvci.subresourceRange.levelCount = 1;
    dvci.subresourceRange.layerCount = 1;
    VK_CHECK(vkCreateImageView(app->device, &dvci, NULL, &app->depth_view));

    app->hdr_format = VK_FORMAT_R16G16B16A16_SFLOAT;
    app->bloom_a_extent.width  = (extent.width  >= 4U) ? (extent.width  / 4U) : 1U;
    app->bloom_a_extent.height = (extent.height >= 4U) ? (extent.height / 4U) : 1U;
    app->bloom_b_extent.width  = (extent.width  >= 8U) ? (extent.width  / 8U) : 1U;
    app->bloom_b_extent.height = (extent.height >= 8U) ? (extent.height / 8U) : 1U;

    for (uint32_t f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
        if (!create_hdr_target(app, extent.width, extent.height, app->hdr_format,
                               &app->hdr_image[f], &app->hdr_mem[f], &app->hdr_view[f]) ||
            !create_hdr_target(app, app->bloom_a_extent.width, app->bloom_a_extent.height, app->hdr_format,
                               &app->bloom_a_image[f], &app->bloom_a_mem[f], &app->bloom_a_view[f]) ||
            !create_hdr_target(app, app->bloom_b_extent.width, app->bloom_b_extent.height, app->hdr_format,
                               &app->bloom_b_image[f], &app->bloom_b_mem[f], &app->bloom_b_view[f])) {
            return false;
        }
    }

    if (create_render_pass_needed) {
        /* 1. Full-Res 16-bit Linear HDR 3D Scene Render Pass (Color FP16 + Depth) */
        VkAttachmentDescription h_att[2];
        memset(h_att, 0, sizeof(h_att));
        h_att[0].format = app->hdr_format;
        h_att[0].samples = VK_SAMPLE_COUNT_1_BIT;
        h_att[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        h_att[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        h_att[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        h_att[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        h_att[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        h_att[0].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        h_att[1].format = app->depth_format;
        h_att[1].samples = VK_SAMPLE_COUNT_1_BIT;
        h_att[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        h_att[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        h_att[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        h_att[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        h_att[1].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        h_att[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

        VkAttachmentReference h_cref = { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
        VkAttachmentReference h_dref = { 1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
        VkSubpassDescription h_sp = {0};
        h_sp.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        h_sp.colorAttachmentCount = 1; h_sp.pColorAttachments = &h_cref;
        h_sp.pDepthStencilAttachment = &h_dref;

        VkSubpassDependency h_deps[2];
        memset(h_deps, 0, sizeof(h_deps));
        h_deps[0].srcSubpass = VK_SUBPASS_EXTERNAL; h_deps[0].dstSubpass = 0;
        h_deps[0].srcStageMask  = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
        h_deps[0].dstStageMask  = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
        h_deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        h_deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        h_deps[1].srcSubpass = 0; h_deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        h_deps[1].srcStageMask  = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        h_deps[1].dstStageMask  = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        h_deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        h_deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

        VkRenderPassCreateInfo h_rpci = {0};
        h_rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        h_rpci.attachmentCount = 2; h_rpci.pAttachments = h_att;
        h_rpci.subpassCount = 1; h_rpci.pSubpasses = &h_sp;
        h_rpci.dependencyCount = 2; h_rpci.pDependencies = h_deps;
        VK_CHECK(vkCreateRenderPass(app->device, &h_rpci, NULL, &app->hdr_render_pass));

        /* 2. HDR Dual-Kawase Bloom Ping-Pong Render Pass (Color FP16 only, no depth) */
        VkAttachmentDescription b_att = {0};
        b_att.format = app->hdr_format;
        b_att.samples = VK_SAMPLE_COUNT_1_BIT;
        b_att.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        b_att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        b_att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        b_att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        b_att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        b_att.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkAttachmentReference b_cref = { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
        VkSubpassDescription b_sp = {0};
        b_sp.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        b_sp.colorAttachmentCount = 1; b_sp.pColorAttachments = &b_cref;
        VkRenderPassCreateInfo b_rpci = {0};
        b_rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        b_rpci.attachmentCount = 1; b_rpci.pAttachments = &b_att;
        b_rpci.subpassCount = 1; b_rpci.pSubpasses = &b_sp;
        b_rpci.dependencyCount = 2; b_rpci.pDependencies = h_deps;
        VK_CHECK(vkCreateRenderPass(app->device, &b_rpci, NULL, &app->bloom_render_pass));

        /* 3. Final Swapchain Composite + Crisp HUD/Navball Render Pass (Color-only, zero depth bandwidth!) */
        VkAttachmentDescription c_att = {0};
        c_att.format = app->swapchain_format;
        c_att.samples = VK_SAMPLE_COUNT_1_BIT;
        c_att.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        c_att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        c_att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        c_att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        c_att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        c_att.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        VkAttachmentReference c_cref = { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
        VkSubpassDescription c_sp = {0};
        c_sp.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        c_sp.colorAttachmentCount = 1; c_sp.pColorAttachments = &c_cref;
        VkSubpassDependency c_dep = {0};
        c_dep.srcSubpass = VK_SUBPASS_EXTERNAL; c_dep.dstSubpass = 0;
        c_dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        c_dep.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        c_dep.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        VkRenderPassCreateInfo c_rpci = {0};
        c_rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        c_rpci.attachmentCount = 1; c_rpci.pAttachments = &c_att;
        c_rpci.subpassCount = 1; c_rpci.pSubpasses = &c_sp;
        c_rpci.dependencyCount = 1; c_rpci.pDependencies = &c_dep;
        VK_CHECK(vkCreateRenderPass(app->device, &c_rpci, NULL, &app->render_pass));

        /* 4. Post-Processing Linear Clamp Sampler + Descriptor Layouts + Pool */
        VkSamplerCreateInfo psci = {0};
        psci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        psci.magFilter = VK_FILTER_LINEAR;
        psci.minFilter = VK_FILTER_LINEAR;
        psci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        psci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        psci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        psci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        VK_CHECK(vkCreateSampler(app->device, &psci, NULL, &app->post_sampler));

        VkDescriptorSetLayoutBinding b_bind = { 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL };
        VkDescriptorSetLayoutCreateInfo b_dlci = {0};
        b_dlci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        b_dlci.bindingCount = 1; b_dlci.pBindings = &b_bind;
        VK_CHECK(vkCreateDescriptorSetLayout(app->device, &b_dlci, NULL, &app->post_bloom_desc_layout));

        VkDescriptorSetLayoutBinding c_binds[2] = {
            { 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL },
            { 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL }
        };
        VkDescriptorSetLayoutCreateInfo c_dlci = {0};
        c_dlci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        c_dlci.bindingCount = 2; c_dlci.pBindings = c_binds;
        VK_CHECK(vkCreateDescriptorSetLayout(app->device, &c_dlci, NULL, &app->post_comp_desc_layout));

        VkDescriptorPoolSize p_psz = { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 5U * MAX_FRAMES_IN_FLIGHT };
        VkDescriptorPoolCreateInfo p_dpci = {0};
        p_dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        p_dpci.maxSets = 4U * MAX_FRAMES_IN_FLIGHT;
        p_dpci.poolSizeCount = 1; p_dpci.pPoolSizes = &p_psz;
        VK_CHECK(vkCreateDescriptorPool(app->device, &p_dpci, NULL, &app->post_desc_pool));

        for (uint32_t f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
            VkDescriptorSetLayout bl_arr[3] = { app->post_bloom_desc_layout, app->post_bloom_desc_layout, app->post_bloom_desc_layout };
            VkDescriptorSet bl_out[3];
            VkDescriptorSetAllocateInfo bai = {0};
            bai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            bai.descriptorPool = app->post_desc_pool;
            bai.descriptorSetCount = 3; bai.pSetLayouts = bl_arr;
            VK_CHECK(vkAllocateDescriptorSets(app->device, &bai, bl_out));
            app->post_extract_ds[f] = bl_out[0];
            app->post_down_ds[f]    = bl_out[1];
            app->post_up_ds[f]      = bl_out[2];

            VkDescriptorSetAllocateInfo cai = {0};
            cai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            cai.descriptorPool = app->post_desc_pool;
            cai.descriptorSetCount = 1; cai.pSetLayouts = &app->post_comp_desc_layout;
            VK_CHECK(vkAllocateDescriptorSets(app->device, &cai, &app->post_comp_ds[f]));
        }
    }

    /* Create HDR & Bloom Framebuffers + Update Post Descriptor Sets (works cleanly on startup AND resize!) */
    for (uint32_t f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
        VkImageView h_views[2] = { app->hdr_view[f], app->depth_view };
        VkFramebufferCreateInfo hfci = {0};
        hfci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        hfci.renderPass = app->hdr_render_pass;
        hfci.attachmentCount = 2; hfci.pAttachments = h_views;
        hfci.width = extent.width; hfci.height = extent.height; hfci.layers = 1;
        VK_CHECK(vkCreateFramebuffer(app->device, &hfci, NULL, &app->hdr_fb[f]));

        VkFramebufferCreateInfo afci = {0};
        afci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        afci.renderPass = app->bloom_render_pass;
        afci.attachmentCount = 1; afci.pAttachments = &app->bloom_a_view[f];
        afci.width = app->bloom_a_extent.width; afci.height = app->bloom_a_extent.height; afci.layers = 1;
        VK_CHECK(vkCreateFramebuffer(app->device, &afci, NULL, &app->bloom_a_fb[f]));

        VkFramebufferCreateInfo bfci = {0};
        bfci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        bfci.renderPass = app->bloom_render_pass;
        bfci.attachmentCount = 1; bfci.pAttachments = &app->bloom_b_view[f];
        bfci.width = app->bloom_b_extent.width; bfci.height = app->bloom_b_extent.height; bfci.layers = 1;
        VK_CHECK(vkCreateFramebuffer(app->device, &bfci, NULL, &app->bloom_b_fb[f]));

        VkDescriptorImageInfo ii_hdr = { app->post_sampler, app->hdr_view[f],     VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL };
        VkDescriptorImageInfo ii_ba  = { app->post_sampler, app->bloom_a_view[f], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL };
        VkDescriptorImageInfo ii_bb  = { app->post_sampler, app->bloom_b_view[f], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL };

        VkWriteDescriptorSet wr[5];
        memset(wr, 0, sizeof(wr));
        wr[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET; wr[0].dstSet = app->post_extract_ds[f]; wr[0].dstBinding = 0;
        wr[0].descriptorCount = 1; wr[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; wr[0].pImageInfo = &ii_hdr;
        wr[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET; wr[1].dstSet = app->post_down_ds[f];    wr[1].dstBinding = 0;
        wr[1].descriptorCount = 1; wr[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; wr[1].pImageInfo = &ii_ba;
        wr[2].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET; wr[2].dstSet = app->post_up_ds[f];      wr[2].dstBinding = 0;
        wr[2].descriptorCount = 1; wr[2].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; wr[2].pImageInfo = &ii_bb;
        wr[3].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET; wr[3].dstSet = app->post_comp_ds[f];    wr[3].dstBinding = 0;
        wr[3].descriptorCount = 1; wr[3].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; wr[3].pImageInfo = &ii_hdr;
        wr[4].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET; wr[4].dstSet = app->post_comp_ds[f];    wr[4].dstBinding = 1;
        wr[4].descriptorCount = 1; wr[4].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; wr[4].pImageInfo = &ii_ba;
        vkUpdateDescriptorSets(app->device, 5, wr, 0, NULL);
    }

    app->framebuffers = (VkFramebuffer *)calloc(app->image_count, sizeof(VkFramebuffer));
    for (uint32_t i = 0; i < app->image_count; ++i) {
        VkFramebufferCreateInfo fci = {0};
        fci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fci.renderPass = app->render_pass;
        fci.attachmentCount = 1;
        fci.pAttachments = &app->swapchain_views[i];
        fci.width = extent.width;
        fci.height = extent.height;
        fci.layers = 1;
        VK_CHECK(vkCreateFramebuffer(app->device, &fci, NULL, &app->framebuffers[i]));
    }

    app->render_finished = (VkSemaphore *)calloc(app->image_count, sizeof(VkSemaphore));
    VkSemaphoreCreateInfo smci = {0};
    smci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
    for (uint32_t i = 0; i < app->image_count; ++i) {
        VK_CHECK(vkCreateSemaphore(app->device, &smci, NULL, &app->render_finished[i]));
    }
    return true;
}

static bool create_shader_module_from_file(VkDevice device, const char *spv_name, VkShaderModule *out_mod) {
    size_t sz = 0;
    uint8_t *code = load_shader_spv(spv_name, &sz);
    if (!code) return false;

    VkShaderModuleCreateInfo smci = {0};
    smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smci.codeSize = sz;
    smci.pCode = (const uint32_t *)code;
    VkResult res = vkCreateShaderModule(device, &smci, NULL, out_mod);
    free(code);
    if (res != VK_SUCCESS) {
        fprintf(stderr, "[Vulkan ERROR] vkCreateShaderModule(%s) failed (%d)\n", spv_name, (int)res);
        return false;
    }
    return true;
}

static bool create_descriptors_and_samplers(VkApp *app) {
    /* 4 samplers per planet descriptor set: AlbedoSpec, DetailAux, TileableRock, TileableEarth */
    VkDescriptorSetLayoutBinding bindings[4];
    memset(bindings, 0, sizeof(bindings));
    for (uint32_t i = 0; i < 4; ++i) {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }

    VkDescriptorSetLayoutCreateInfo dlci = {0};
    dlci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dlci.bindingCount = 4;
    dlci.pBindings = bindings;
    VK_CHECK(vkCreateDescriptorSetLayout(app->device, &dlci, NULL, &app->planet_desc_layout));

    VkDescriptorPoolSize pool_size = { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, SIM_BODY_COUNT * 4 };
    VkDescriptorPoolCreateInfo dpci = {0};
    dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpci.maxSets = SIM_BODY_COUNT;
    dpci.poolSizeCount = 1;
    dpci.pPoolSizes = &pool_size;
    VK_CHECK(vkCreateDescriptorPool(app->device, &dpci, NULL, &app->planet_desc_pool));

    VkDescriptorSetLayout layouts[SIM_BODY_COUNT];
    for (int i = 0; i < SIM_BODY_COUNT; ++i) layouts[i] = app->planet_desc_layout;

    VkDescriptorSetAllocateInfo dsai = {0};
    dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsai.descriptorPool = app->planet_desc_pool;
    dsai.descriptorSetCount = SIM_BODY_COUNT;
    dsai.pSetLayouts = layouts;
    VK_CHECK(vkAllocateDescriptorSets(app->device, &dsai, app->body_desc_sets));

    /* Smooth trilinear mipmapped planet sampler (zero mipmap band rings; only 2 taps/px from orbit!) */
    VkSamplerCreateInfo sci = {0};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.anisotropyEnable = app->anisotropy_supported ? VK_TRUE : VK_FALSE;
    sci.maxAnisotropy = app->max_anisotropy;
    sci.minLod = 0.0f;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    sci.borderColor = VK_BORDER_COLOR_INT_OPAQUE_BLACK;
    VK_CHECK(vkCreateSampler(app->device, &sci, NULL, &app->planet_sampler));

    /* Smooth trilinear tileable detail sampler (only sampled close-up below camDistR < 0.65) */
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    VK_CHECK(vkCreateSampler(app->device, &sci, NULL, &app->detail_sampler));

    return true;
}

static bool create_graphics_pipelines(VkApp *app) {
    VkShaderModule sky_vs = VK_NULL_HANDLE, sky_fs = VK_NULL_HANDLE;
    VkShaderModule planet_vs = VK_NULL_HANDLE, planet_fs = VK_NULL_HANDLE;
    VkShaderModule clouds_vs = VK_NULL_HANDLE, clouds_fs = VK_NULL_HANDLE;
    VkShaderModule atmo_vs = VK_NULL_HANDLE, atmo_fs = VK_NULL_HANDLE;
    VkShaderModule unlit_vs = VK_NULL_HANDLE, unlit_fs = VK_NULL_HANDLE;
    VkShaderModule plume_vs = VK_NULL_HANDLE, plume_fs = VK_NULL_HANDLE;
    VkShaderModule post_vs = VK_NULL_HANDLE, post_bl_fs = VK_NULL_HANDLE, post_cp_fs = VK_NULL_HANDLE;

    bool loaded =
        create_shader_module_from_file(app->device, "sky.vert.spv", &sky_vs) &&
        create_shader_module_from_file(app->device, "sky.frag.spv", &sky_fs) &&
        create_shader_module_from_file(app->device, "planet.vert.spv", &planet_vs) &&
        create_shader_module_from_file(app->device, "planet.frag.spv", &planet_fs) &&
        create_shader_module_from_file(app->device, "clouds.vert.spv", &clouds_vs) &&
        create_shader_module_from_file(app->device, "clouds.frag.spv", &clouds_fs) &&
        create_shader_module_from_file(app->device, "atmo.vert.spv", &atmo_vs) &&
        create_shader_module_from_file(app->device, "atmo.frag.spv", &atmo_fs) &&
        create_shader_module_from_file(app->device, "unlit.vert.spv", &unlit_vs) &&
        create_shader_module_from_file(app->device, "unlit.frag.spv", &unlit_fs) &&
        create_shader_module_from_file(app->device, "plume.vert.spv", &plume_vs) &&
        create_shader_module_from_file(app->device, "plume.frag.spv", &plume_fs) &&
        create_shader_module_from_file(app->device, "post.vert.spv", &post_vs) &&
        create_shader_module_from_file(app->device, "post_bloom.frag.spv", &post_bl_fs) &&
        create_shader_module_from_file(app->device, "post_composite.frag.spv", &post_cp_fs);
    if (!loaded) {
        if (sky_vs) vkDestroyShaderModule(app->device, sky_vs, NULL);
        if (sky_fs) vkDestroyShaderModule(app->device, sky_fs, NULL);
        if (planet_vs) vkDestroyShaderModule(app->device, planet_vs, NULL);
        if (planet_fs) vkDestroyShaderModule(app->device, planet_fs, NULL);
        if (clouds_vs) vkDestroyShaderModule(app->device, clouds_vs, NULL);
        if (clouds_fs) vkDestroyShaderModule(app->device, clouds_fs, NULL);
        if (atmo_vs) vkDestroyShaderModule(app->device, atmo_vs, NULL);
        if (atmo_fs) vkDestroyShaderModule(app->device, atmo_fs, NULL);
        if (unlit_vs) vkDestroyShaderModule(app->device, unlit_vs, NULL);
        if (unlit_fs) vkDestroyShaderModule(app->device, unlit_fs, NULL);
        if (plume_vs) vkDestroyShaderModule(app->device, plume_vs, NULL);
        if (plume_fs) vkDestroyShaderModule(app->device, plume_fs, NULL);
        if (post_vs) vkDestroyShaderModule(app->device, post_vs, NULL);
        if (post_bl_fs) vkDestroyShaderModule(app->device, post_bl_fs, NULL);
        if (post_cp_fs) vkDestroyShaderModule(app->device, post_cp_fs, NULL);
        return false;
    }

    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimSkyPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->sky_pipe_layout));
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimPlanetPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1; plci.pSetLayouts = &app->planet_desc_layout;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->planet_pipe_layout));
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimAtmoPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->atmo_pipe_layout));
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimUnlitPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->unlit_pipe_layout));
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimPlumePush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->plume_pipe_layout));
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimPostBloomPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1; plci.pSetLayouts = &app->post_bloom_desc_layout;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->post_bloom_pipe_layout));
    }
    {
        VkPushConstantRange pcr = { VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(SimPostCompPush) };
        VkPipelineLayoutCreateInfo plci = {0};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1; plci.pSetLayouts = &app->post_comp_desc_layout;
        plci.pushConstantRangeCount = 1; plci.pPushConstantRanges = &pcr;
        VK_CHECK(vkCreatePipelineLayout(app->device, &plci, NULL, &app->post_comp_pipe_layout));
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

    VkPipelineVertexInputStateCreateInfo empty_vi = {0};
    empty_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;

    VkVertexInputBindingDescription tex_bind = { 0, sizeof(SimTexVertex), VK_VERTEX_INPUT_RATE_VERTEX };
    VkVertexInputAttributeDescription tex_attrs[3];
    memset(tex_attrs, 0, sizeof(tex_attrs));
    tex_attrs[0].location = 0; tex_attrs[0].format = VK_FORMAT_R32G32B32_SFLOAT; tex_attrs[0].offset = (uint32_t)offsetof(SimTexVertex, pos);
    tex_attrs[1].location = 1; tex_attrs[1].format = VK_FORMAT_R32G32B32_SFLOAT; tex_attrs[1].offset = (uint32_t)offsetof(SimTexVertex, normal);
    tex_attrs[2].location = 2; tex_attrs[2].format = VK_FORMAT_R32G32_SFLOAT;    tex_attrs[2].offset = (uint32_t)offsetof(SimTexVertex, uv);
    VkPipelineVertexInputStateCreateInfo tex_vi = {0};
    tex_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    tex_vi.vertexBindingDescriptionCount = 1; tex_vi.pVertexBindingDescriptions = &tex_bind;
    tex_vi.vertexAttributeDescriptionCount = 3; tex_vi.pVertexAttributeDescriptions = tex_attrs;

    VkVertexInputBindingDescription col_bind = { 0, sizeof(SimVertex), VK_VERTEX_INPUT_RATE_VERTEX };
    VkVertexInputAttributeDescription col_attrs[3];
    memset(col_attrs, 0, sizeof(col_attrs));
    col_attrs[0].location = 0; col_attrs[0].format = VK_FORMAT_R32G32B32_SFLOAT; col_attrs[0].offset = (uint32_t)offsetof(SimVertex, pos);
    col_attrs[1].location = 1; col_attrs[1].format = VK_FORMAT_R32G32B32_SFLOAT; col_attrs[1].offset = (uint32_t)offsetof(SimVertex, normal);
    col_attrs[2].location = 2; col_attrs[2].format = VK_FORMAT_R32G32B32_SFLOAT; col_attrs[2].offset = (uint32_t)offsetof(SimVertex, color);
    VkPipelineVertexInputStateCreateInfo col_vi = {0};
    col_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    col_vi.vertexBindingDescriptionCount = 1; col_vi.pVertexBindingDescriptions = &col_bind;
    col_vi.vertexAttributeDescriptionCount = 3; col_vi.pVertexAttributeDescriptions = col_attrs;

    VkPipelineInputAssemblyStateCreateInfo ia = {0};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkPipelineRasterizationStateCreateInfo rs = {0};
    rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = VK_CULL_MODE_BACK_BIT;
    rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    rs.lineWidth = 1.0f;

    VkPipelineDepthStencilStateCreateInfo ds = {0};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = VK_TRUE;
    ds.depthWriteEnable = VK_TRUE;
    ds.depthCompareOp = VK_COMPARE_OP_LESS;

    VkPipelineColorBlendAttachmentState cb_opaque = {0};
    cb_opaque.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                               VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;

    VkPipelineColorBlendAttachmentState cb_add = cb_opaque;
    cb_add.blendEnable = VK_TRUE;
    cb_add.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.dstColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.colorBlendOp = VK_BLEND_OP_ADD;
    cb_add.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_add.alphaBlendOp = VK_BLEND_OP_ADD;

    VkPipelineColorBlendAttachmentState cb_trans = cb_opaque;
    cb_trans.blendEnable = VK_TRUE;
    cb_trans.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_trans.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_trans.colorBlendOp = VK_BLEND_OP_ADD;
    cb_trans.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_trans.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_trans.alphaBlendOp = VK_BLEND_OP_ADD;

    VkPipelineColorBlendAttachmentState cb_alpha = cb_opaque;
    cb_alpha.blendEnable = VK_TRUE;
    cb_alpha.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    cb_alpha.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_alpha.colorBlendOp = VK_BLEND_OP_ADD;
    cb_alpha.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cb_alpha.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cb_alpha.alphaBlendOp = VK_BLEND_OP_ADD;

    VkPipelineColorBlendStateCreateInfo cb = {0};
    cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    cb.attachmentCount = 1;
    cb.pAttachments = &cb_opaque;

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
    pci.pVertexInputState = &empty_vi;
    pci.pInputAssemblyState = &ia;
    pci.pViewportState = &vp;
    pci.pRasterizationState = &rs;
    pci.pMultisampleState = &ms;
    pci.pDepthStencilState = &ds;
    pci.pColorBlendState = &cb;
    pci.pDynamicState = &dyn;
    pci.renderPass = app->hdr_render_pass;
    pci.subpass = 0;

    /* 1. Procedural Night Sky */
    stages[0].module = sky_vs; stages[1].module = sky_fs;
    pci.layout = app->sky_pipe_layout;
    rs.cullMode = VK_CULL_MODE_NONE;
    ds.depthTestEnable = VK_FALSE; ds.depthWriteEnable = VK_FALSE;
    cb.pAttachments = &cb_opaque;
    VkResult r0 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_sky);

    /* 2. Planet Surface (STRICT backface culling + mipmapped detail maps) */
    stages[0].module = planet_vs; stages[1].module = planet_fs;
    pci.pVertexInputState = &tex_vi;
    pci.layout = app->planet_pipe_layout;
    rs.cullMode = VK_CULL_MODE_BACK_BIT;
    ds.depthTestEnable = VK_TRUE; ds.depthWriteEnable = VK_TRUE;
    cb.pAttachments = &cb_opaque;
    VkResult r1 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_planet);

    /* 3. Translucent Cloud Deck (single-sided culling halves cloud overdraw!) */
    stages[0].module = clouds_vs; stages[1].module = clouds_fs;
    pci.layout = app->planet_pipe_layout;
    rs.cullMode = VK_CULL_MODE_BACK_BIT;
    ds.depthTestEnable = VK_TRUE; ds.depthWriteEnable = VK_FALSE;
    cb.pAttachments = &cb_alpha;
    VkResult r2 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_clouds);
    rs.cullMode = VK_CULL_MODE_FRONT_BIT;
    VkResult r2_in = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_clouds_inner);
    if (r2 == VK_SUCCESS) r2 = r2_in;

    /* 4. Rayleigh + Mie Atmosphere Shell (Hardware Early-Z culls 100% of planet disc pixels!) */
    stages[0].module = atmo_vs; stages[1].module = atmo_fs;
    pci.layout = app->atmo_pipe_layout;
    rs.cullMode = VK_CULL_MODE_FRONT_BIT;
    ds.depthTestEnable = VK_TRUE; ds.depthWriteEnable = VK_FALSE;
    cb.pAttachments = &cb_trans;
    VkResult r3 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_atmo);

    /* 5. Unlit Solid (Saturn rings) */
    stages[0].module = unlit_vs; stages[1].module = unlit_fs;
    pci.pVertexInputState = &col_vi;
    pci.layout = app->unlit_pipe_layout;
    rs.cullMode = VK_CULL_MODE_BACK_BIT;
    ds.depthTestEnable = VK_TRUE; ds.depthWriteEnable = VK_TRUE;
    cb.pAttachments = &cb_opaque;
    VkResult r4 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_unlit_solid);

    /* 6. Unlit Lines (Orbits, trajectory, beacons) */
    ia.topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
    rs.cullMode = VK_CULL_MODE_NONE;
    ds.depthTestEnable = VK_TRUE; ds.depthWriteEnable = VK_FALSE;
    VkResult r5 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_unlit_lines);

    /* 7. Volumetric Exhaust Plume (Craft PBR & Shadow pipelines live in craft_vk.c) */
    stages[0].module = plume_vs; stages[1].module = plume_fs;
    pci.layout = app->plume_pipe_layout;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    rs.cullMode = VK_CULL_MODE_NONE;
    ds.depthTestEnable = VK_TRUE; ds.depthWriteEnable = VK_FALSE;
    cb.pAttachments = &cb_add;
    VkResult r6 = VK_SUCCESS;
    VkResult r7 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_plume);

    /* 8. Fullscreen HDR Dual-Kawase Bloom & AgX Filmic Composite Pipelines */
    stages[0].module = post_vs; stages[1].module = post_bl_fs;
    pci.pVertexInputState = &empty_vi;
    pci.renderPass = app->bloom_render_pass;
    pci.layout = app->post_bloom_pipe_layout;
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    rs.cullMode = VK_CULL_MODE_NONE;
    ds.depthTestEnable = VK_FALSE; ds.depthWriteEnable = VK_FALSE;
    cb.pAttachments = &cb_opaque;
    VkResult r8 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_post_bloom);

    stages[0].module = post_vs; stages[1].module = post_cp_fs;
    pci.renderPass = app->render_pass;
    pci.layout = app->post_comp_pipe_layout;
    VkResult r9 = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1, &pci, NULL, &app->pipeline_post_comp);
    if (r8 == VK_SUCCESS) r8 = r9;

    vkDestroyShaderModule(app->device, sky_vs, NULL);
    vkDestroyShaderModule(app->device, sky_fs, NULL);
    vkDestroyShaderModule(app->device, planet_vs, NULL);
    vkDestroyShaderModule(app->device, planet_fs, NULL);
    vkDestroyShaderModule(app->device, clouds_vs, NULL);
    vkDestroyShaderModule(app->device, clouds_fs, NULL);
    vkDestroyShaderModule(app->device, atmo_vs, NULL);
    vkDestroyShaderModule(app->device, atmo_fs, NULL);
    vkDestroyShaderModule(app->device, unlit_vs, NULL);
    vkDestroyShaderModule(app->device, unlit_fs, NULL);
    vkDestroyShaderModule(app->device, plume_vs, NULL);
    vkDestroyShaderModule(app->device, plume_fs, NULL);
    vkDestroyShaderModule(app->device, post_vs, NULL);
    vkDestroyShaderModule(app->device, post_bl_fs, NULL);
    vkDestroyShaderModule(app->device, post_cp_fs, NULL);

    if (r0 || r1 || r2 || r3 || r4 || r5 || r6 || r7 || r8) {
        fprintf(stderr, "[Vulkan ERROR] Pipeline creation failed\n");
        return false;
    }
    return true;
}

static bool recreate_swapchain(VkApp *app) {
    if (!app || !app->device || !app->window) return false;
    int dw = 0, dh = 0;
    SDL_Vulkan_GetDrawableSize(app->window, &dw, &dh);
#ifdef __ANDROID__
    if (dw <= 0 || dh <= 0 || !app->surface) {
        app->need_surface_rebuild = true;
        return true; /* Wait cleanly for Android surfaceCreated instead of crashing/exiting */
    }
#else
    while (dw == 0 || dh == 0) {
        SDL_Event e;
        SDL_WaitEvent(&e);
        if (e.type == SDL_QUIT) return false;
        SDL_Vulkan_GetDrawableSize(app->window, &dw, &dh);
    }
#endif
    vkDeviceWaitIdle(app->device);
    cleanup_swapchain(app);
    if (!create_swapchain_and_targets(app, false)) {
#ifdef __ANDROID__
        app->need_surface_rebuild = true;
        return true;
#else
        return false;
#endif
    }
    app->framebuffer_resized = false;
    return true;
}

/* Full VkSurfaceKHR + VkSwapchainKHR rebuild for Android foreground resume & VK_ERROR_SURFACE_LOST_KHR */
static bool recreate_surface_and_swapchain(VkApp *app) {
    if (!app || !app->device || !app->window || !app->instance) return false;
    int dw = 0, dh = 0;
    SDL_Vulkan_GetDrawableSize(app->window, &dw, &dh);
    if (dw <= 0 || dh <= 0) {
        app->need_surface_rebuild = true;
        return true; /* Window not yet visible; retry on next tick */
    }

    vkDeviceWaitIdle(app->device);
    cleanup_swapchain(app);
    if (app->surface) {
        vkDestroySurfaceKHR(app->instance, app->surface, NULL);
        app->surface = VK_NULL_HANDLE;
    }
    if (!SDL_Vulkan_CreateSurface(app->window, app->instance, &app->surface)) {
        fprintf(stderr, "[Vulkan WARN] SDL_Vulkan_CreateSurface retry pending: %s\n", SDL_GetError());
        app->need_surface_rebuild = true;
        return true;
    }

    VkBool32 sup = VK_FALSE;
    vkGetPhysicalDeviceSurfaceSupportKHR(app->phys_device, app->present_family, app->surface, &sup);
    if (!sup) {
        fprintf(stderr, "[Vulkan WARN] Recreated surface not yet presentable, retrying...\n");
        app->need_surface_rebuild = true;
        return true;
    }

    if (!create_swapchain_and_targets(app, false)) {
        app->need_surface_rebuild = true;
        return true;
    }
    app->need_surface_rebuild = false;
    app->framebuffer_resized = false;
    return true;
}

static bool reload_planet_textures(VkApp *app, const SimSolarSystem *sys, const SimModManager *mods) {
    vkDeviceWaitIdle(app->device);
    SimPlanetTextures cpu_planets[SIM_BODY_COUNT];
    memset(cpu_planets, 0, sizeof(cpu_planets));
    AssetGenBatch batch;
    memset(&batch, 0, sizeof(batch));
    batch.sys = sys;
    batch.mods = mods;
    batch.planets = cpu_planets;
    atomic_init(&batch.failed, 0);
    sim_jobs_parallel_for(&app->jobs, (uint32_t)SIM_BODY_COUNT, 1U, asset_gen_range_fn, &batch);
    if (atomic_load(&batch.failed) != 0) {
        for (int i = 0; i < SIM_BODY_COUNT; ++i) sim_planet_textures_free(&cpu_planets[i]);
        return false;
    }
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        destroy_gpu_texture(app, &app->body_albedo[i]);
        destroy_gpu_texture(app, &app->body_detail[i]);
        bool ok = upload_rgba_texture(app, cpu_planets[i].width, cpu_planets[i].height,
                                      cpu_planets[i].albedo_spec, true, &app->body_albedo[i]) &&
                  upload_rgba_texture(app, cpu_planets[i].width, cpu_planets[i].height,
                                      cpu_planets[i].detail_aux, true, &app->body_detail[i]);
        sim_planet_textures_free(&cpu_planets[i]);
        if (!ok) {
            for (int r = i + 1; r < SIM_BODY_COUNT; ++r) sim_planet_textures_free(&cpu_planets[r]);
            return false;
        }
        VkDescriptorImageInfo img_info[2];
        memset(img_info, 0, sizeof(img_info));
        img_info[0].sampler = app->planet_sampler; img_info[0].imageView = app->body_albedo[i].view; img_info[0].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        img_info[1].sampler = app->planet_sampler; img_info[1].imageView = app->body_detail[i].view; img_info[1].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkWriteDescriptorSet writes[2];
        memset(writes, 0, sizeof(writes));
        for (uint32_t bd = 0; bd < 2; ++bd) {
            writes[bd].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[bd].dstSet = app->body_desc_sets[i];
            writes[bd].dstBinding = bd;
            writes[bd].descriptorCount = 1;
            writes[bd].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            writes[bd].pImageInfo = &img_info[bd];
        }
        vkUpdateDescriptorSets(app->device, 2, writes, 0, NULL);
    }
    fprintf(stdout, "[OrbitSim 8.0] Hot-reloaded planetary textures (pack: %s)\n",
            (mods && mods->active_pack_idx >= 0) ? mods->packs[mods->active_pack_idx].name : "Stock");
    return true;
}

static bool upload_all_assets(VkApp *app, const SimSolarSystem *sys, SimVessel *vessel,
                              const SimModManager *mods) {
    uint64_t t_start = SDL_GetPerformanceCounter();
    fprintf(stdout, "[OrbitSim 8.0] Building LODs + %u-lane parallel HD textures & PBR atlas...\n",
            sim_jobs_thread_count(&app->jobs));
    fflush(stdout);

    /* 1. Smooth HD static Planet LODs (LOD0: 96x48, LOD1: 48x24, LOD2: 24x12 -> crisp circular horizon!) */
    const uint32_t lod_stacks[3] = { 48, 24, 12 };
    const uint32_t lod_slices[3] = { 96, 48, 24 };
    for (int l = 0; l < 3; ++l) {
        SimTexMesh m = {0};
        if (!sim_mesh_build_uv_sphere(&m, lod_stacks[l], lod_slices[l])) return false;
        bool ok = upload_tex_mesh(app, &m, &app->planet_lod[l]);
        sim_tex_mesh_free(&m);
        if (!ok) return false;
    }

    const uint32_t atmo_stacks[2] = { 32, 16 };
    const uint32_t atmo_slices[2] = { 64, 32 };
    for (int l = 0; l < 2; ++l) {
        SimTexMesh m = {0};
        if (!sim_mesh_build_uv_sphere(&m, atmo_stacks[l], atmo_slices[l])) return false;
        bool ok = upload_tex_mesh(app, &m, &app->atmo_lod[l]);
        sim_tex_mesh_free(&m);
        if (!ok) return false;
    }

    /* 2. Generate all 13 planet maps + 2 detail maps in parallel across SimJobSystem */
    SimPlanetTextures cpu_planets[SIM_BODY_COUNT];
    memset(cpu_planets, 0, sizeof(cpu_planets));
    SimDetailTexture cpu_rock = {0}, cpu_earth = {0};

    AssetGenBatch batch;
    batch.sys = sys;
    batch.mods = mods;
    batch.planets = cpu_planets;
    batch.det_rock = &cpu_rock;
    batch.det_earth = &cpu_earth;
    atomic_init(&batch.failed, 0);
    sim_jobs_parallel_for(&app->jobs, (uint32_t)SIM_BODY_COUNT + 2U, 1U, asset_gen_range_fn, &batch);

    if (atomic_load(&batch.failed) != 0) {
        for (int i = 0; i < SIM_BODY_COUNT; ++i) sim_planet_textures_free(&cpu_planets[i]);
        sim_detail_texture_free(&cpu_rock);
        sim_detail_texture_free(&cpu_earth);
        return false;
    }

    /* Upload shared tileable detail maps with full GPU mipmap chains */
    bool ok_det = upload_rgba_texture(app, cpu_rock.size, cpu_rock.size, cpu_rock.rgba, true, &app->detail_rock_tex) &&
                  upload_rgba_texture(app, cpu_earth.size, cpu_earth.size, cpu_earth.rgba, true, &app->detail_earth_tex);
    sim_detail_texture_free(&cpu_rock);
    sim_detail_texture_free(&cpu_earth);
    if (!ok_det) {
        for (int i = 0; i < SIM_BODY_COUNT; ++i) sim_planet_textures_free(&cpu_planets[i]);
        return false;
    }

    /* Upload all 13 worlds with GPU mipmaps + bind all 4 samplers per descriptor set */
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        const SimCelestialBody *b = &sys->bodies[i];
        app->body_atmo[i] = sim_atmo_config_for_body((SimBodyId)i);

        bool ok_t0 = upload_rgba_texture(app, cpu_planets[i].width, cpu_planets[i].height,
                                         cpu_planets[i].albedo_spec, true, &app->body_albedo[i]);
        bool ok_t1 = ok_t0 && upload_rgba_texture(app, cpu_planets[i].width, cpu_planets[i].height,
                                                  cpu_planets[i].detail_aux, true, &app->body_detail[i]);
        sim_planet_textures_free(&cpu_planets[i]);
        if (!ok_t1) {
            for (int r = i + 1; r < SIM_BODY_COUNT; ++r) sim_planet_textures_free(&cpu_planets[r]);
            return false;
        }

        VkDescriptorImageInfo img_info[4];
        memset(img_info, 0, sizeof(img_info));
        img_info[0].sampler = app->planet_sampler;
        img_info[0].imageView = app->body_albedo[i].view;
        img_info[0].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        img_info[1].sampler = app->planet_sampler;
        img_info[1].imageView = app->body_detail[i].view;
        img_info[1].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        img_info[2].sampler = app->detail_sampler;
        img_info[2].imageView = app->detail_rock_tex.view;
        img_info[2].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        img_info[3].sampler = app->detail_sampler;
        img_info[3].imageView = app->detail_earth_tex.view;
        img_info[3].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        VkWriteDescriptorSet writes[4];
        memset(writes, 0, sizeof(writes));
        for (uint32_t bd = 0; bd < 4; ++bd) {
            writes[bd].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[bd].dstSet = app->body_desc_sets[i];
            writes[bd].dstBinding = bd;
            writes[bd].descriptorCount = 1;
            writes[bd].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            writes[bd].pImageInfo = &img_info[bd];
        }
        vkUpdateDescriptorSets(app->device, 4, writes, 0, NULL);

        if (b->parent_idx >= 0) {
            SimMesh orb = {0};
            if (!sim_mesh_build_orbit_lines(&orb, b, 192)) return false;
            bool ok_orb = upload_mesh(app, &orb, &app->orbit_meshes[i]);
            sim_mesh_free(&orb);
            if (!ok_orb) return false;
        }
    }

    const SimCelestialBody *saturn = &sys->bodies[SIM_BODY_SATURN];
    SimMesh rings = {0};
    if (!sim_mesh_build_rings_unit(&rings, saturn->ring_inner_r, saturn->ring_outer_r)) return false;
    bool ok_rings = upload_mesh(app, &rings, &app->saturn_rings_mesh);
    sim_mesh_free(&rings);
    if (!ok_rings) return false;

    SimMesh beacon = {0};
    if (!sim_mesh_build_beacon_unit(&beacon)) return false;
    bool ok_beacon = upload_mesh(app, &beacon, &app->beacon_mesh);
    sim_mesh_free(&beacon);
    if (!ok_beacon) return false;

    if (!craft_vk_init_ex(&app->craft, app->phys_device, app->device, app->graphics_queue,
                          app->cmd_pool, app->hdr_render_pass, app->anisotropy_supported,
                          app->max_anisotropy, app->mip_blit_supported, SIM_SHADER_DIR,
                          vessel, &app->jobs)) {
        return false;
    }
    if (vessel) vessel->mesh_dirty = true; /* First craft_vk_sync_world populates live-TVC active_vb */

    if (!sim_hud_vk_init_ex(&app->hud, app->phys_device, app->device, app->graphics_queue,
                            app->cmd_pool, app->render_pass, app->hdr_render_pass, app->anisotropy_supported,
                         app->max_anisotropy, app->mip_blit_supported, SIM_SHADER_DIR)) {
        return false;
    }

    SimMesh plume = {0};
    if (!sim_vessel_build_plume_mesh(&plume)) return false;
    bool ok_plume = upload_mesh(app, &plume, &app->plume_mesh);
    sim_mesh_free(&plume);
    if (!ok_plume) return false;

    SimMesh reentry_m = {0};
    if (!sim_vessel_build_reentry_mesh(&reentry_m)) return false;
    bool ok_reentry = upload_mesh(app, &reentry_m, &app->reentry_mesh);
    sim_mesh_free(&reentry_m);
    if (!ok_reentry) return false;

    VkMemoryPropertyFlags host_flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (uint32_t i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        if (!create_gpu_buffer(app, (VkDeviceSize)SIM_TRAJ_MAX_VERTS * sizeof(SimVertex),
                               VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, host_flags, NULL, &app->traj_vb[i]) ||
            !create_gpu_buffer(app, (VkDeviceSize)SIM_TRAJ_MAX_VERTS * sizeof(SimVertex),
                               VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, host_flags, NULL, &app->preview_vb[i]) ||
            !create_gpu_buffer(app, (VkDeviceSize)SIM_VAB_MAX_OVERLAY_V * sizeof(SimVertex),
                               VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, host_flags, NULL, &app->vab_overlay_vb[i])) {
            return false;
        }
    }

    double load_ms = (double)(SDL_GetPerformanceCounter() - t_start) * 1000.0 / (double)SDL_GetPerformanceFrequency();
    fprintf(stdout, "[OrbitSim 8.0] Ready in %.0f ms! (%u CPU lanes | VAB/SPH + Mods + WAV Audio + Replay + Menu | Aniso:%.0fx)\n",
            load_ms, sim_jobs_thread_count(&app->jobs), app->max_anisotropy);
    return true;
}

static bool vk_app_init(VkApp *app, const SimSolarSystem *sys, SimVessel *vessel,
                        const SimModManager *mods, int32_t init_w, int32_t init_h, bool init_fs) {
    if (!sim_jobs_init(&app->jobs, 0)) {
        fprintf(stderr, "[SimJobs ERROR] Failed to initialize worker thread pool\n");
        return false;
    }
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS | SDL_INIT_TIMER) != 0) {
        fprintf(stderr, "[SDL ERROR] %s\n", SDL_GetError());
        return false;
    }
    app->render_mutex = SDL_CreateMutex();

#ifdef __ANDROID__
    (void)init_w; (void)init_h; (void)init_fs;
    SDL_SetHint(SDL_HINT_ORIENTATIONS, "LandscapeLeft LandscapeRight");
    uint32_t wflags = SDL_WINDOW_VULKAN | SDL_WINDOW_FULLSCREEN | SDL_WINDOW_SHOWN;
    app->window = SDL_CreateWindow(
        "OrbitSim",
        SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED,
        0, 0, wflags
    );
#else
    uint32_t wflags = SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_SHOWN |
                      (init_fs ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0U);
    app->window = SDL_CreateWindow(
        "OrbitSim [8.0 NextGen FINAL] | 3D VAB/SPH Hangar, Mods, Texturepacks & Orbital Docking",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        (init_w >= 640) ? init_w : 1280, (init_h >= 400) ? init_h : 720,
        wflags
    );
#endif
    if (!app->window) {
        fprintf(stderr, "[SDL ERROR] Window creation failed: %s\n", SDL_GetError());
        return false;
    }

    uint32_t ext_count = 0;
    if (!SDL_Vulkan_GetInstanceExtensions(app->window, &ext_count, NULL)) return false;
    const char **exts = (const char **)calloc(ext_count, sizeof(const char *));
    if (!SDL_Vulkan_GetInstanceExtensions(app->window, &ext_count, exts)) {
        free(exts);
        return false;
    }

    VkApplicationInfo ai = {0};
    ai.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    ai.pApplicationName = "OrbitSim";
    ai.applicationVersion = VK_MAKE_VERSION(8, 0, 0);
    ai.pEngineName = "OrbitSimC11";
    ai.engineVersion = VK_MAKE_VERSION(8, 0, 0);
#ifdef __ANDROID__
    /* Use Vulkan 1.1 on Android for maximum phone GPU compatibility (Adreno/Mali/PowerVR/Xclipse) */
    ai.apiVersion = VK_API_VERSION_1_1;
#else
    ai.apiVersion = VK_API_VERSION_1_2;
#endif

    VkInstanceCreateInfo ici = {0};
    ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ici.pApplicationInfo = &ai;
    ici.enabledExtensionCount = ext_count;
    ici.ppEnabledExtensionNames = exts;

    VkResult ires = vkCreateInstance(&ici, NULL, &app->instance);
    free(exts);
    if (ires != VK_SUCCESS) {
        fprintf(stderr, "[Vulkan ERROR] vkCreateInstance failed (%d)\n", (int)ires);
        return false;
    }

    if (!SDL_Vulkan_CreateSurface(app->window, app->instance, &app->surface)) return false;
    if (!pick_physical_device(app)) return false;
    if (!create_logical_device(app)) return false;
    if (!create_swapchain_and_targets(app, true)) return false;
    if (!create_descriptors_and_samplers(app)) return false;
    if (!create_graphics_pipelines(app)) return false;

    VkCommandPoolCreateInfo cpci = {0};
    cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpci.queueFamilyIndex = app->graphics_family;
    VK_CHECK(vkCreateCommandPool(app->device, &cpci, NULL, &app->cmd_pool));

    VkCommandBufferAllocateInfo cbai = {0};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = app->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = MAX_FRAMES_IN_FLIGHT;
    VK_CHECK(vkAllocateCommandBuffers(app->device, &cbai, app->cmd_buffers));

    VkSemaphoreCreateInfo smci = {0};
    smci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
    VkFenceCreateInfo fci = {0};
    fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    for (uint32_t i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
        VK_CHECK(vkCreateSemaphore(app->device, &smci, NULL, &app->image_available[i]));
        VK_CHECK(vkCreateFence(app->device, &fci, NULL, &app->in_flight[i]));
    }

    return upload_all_assets(app, sys, vessel, mods);
}

static void focus_map_on_body(SimCamera *cam, const SimSolarSystem *sys,
                              SimViewState *view, int32_t body_idx, bool reset_dist) {
    if (body_idx < 0) body_idx = SIM_BODY_COUNT - 1;
    if (body_idx >= SIM_BODY_COUNT) body_idx = 0;
    view->focus_body = body_idx;

    const SimCelestialBody *b = &sys->bodies[body_idx];
    cam->focus_pos_m = b->pos_m;
    sim_camera_reset_pan(cam);
    cam->min_dist_m = b->radius_m * 1.12;
    cam->max_dist_m = 45.0 * SIM_AU_M;
    if (reset_dist) {
        double mult = (body_idx == SIM_BODY_SATURN) ? 5.0 : 3.4;
        cam->distance_m = b->radius_m * mult;
    }
    sim_solar_print_ephemeris(sys, body_idx);
}

static int compare_bodies_back_to_front(const void *a, const void *b) {
    const BodySortEntry *ea = (const BodySortEntry *)a;
    const BodySortEntry *eb = (const BodySortEntry *)b;
    if (ea->dist_m < eb->dist_m) return 1;
    if (ea->dist_m > eb->dist_m) return -1;
    return 0;
}

static void draw_mesh_cmd(VkCommandBuffer cmd, const GpuMesh *mesh) {
    VkDeviceSize vb_offset = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &mesh->vb.buffer, &vb_offset);
    vkCmdBindIndexBuffer(cmd, mesh->ib.buffer, 0, VK_INDEX_TYPE_UINT32);
    vkCmdDrawIndexed(cmd, mesh->index_count, 1, 0, 0, 0);
}


typedef enum {
    SB_TGT_NONE = 0,
    SB_TGT_MAIN_CAM,   /* Main vertical camera scrollbar (VAB / Flight / Map / IVA) */
    SB_TGT_VAB_CAT,    /* VAB Left Parts Catalog vertical scrollbar */
    SB_TGT_VAB_PARTS   /* VAB Right Stages & Parts vertical scrollbar */
} SimScrollTarget;

typedef struct {
    SimScrollTarget active;
    bool by_touch;
    int64_t finger_id;
} SimScrollDrag;

static bool ui_main_scrollbar_rect(bool in_menu, bool in_vab, bool in_crash,
                                   bool in_map, bool in_iva, bool mobile,
                                   float ww, float wh,
                                   float out_r[4], bool *out_has_reset) {
    if (in_menu || in_crash || ww < 400.0f || wh < 260.0f) return false;
    float sc = sim_clampf(wh / 720.0f, 0.85f, 1.75f);
    float w  = mobile ? (28.0f * sc) : 22.0f;

    if (in_vab) {
        /* Right edge of 3D hangar viewport, immediately left of Right Panel (rw=294, margin=10) */
        float rx = ww - 294.0f - 10.0f;
        out_r[0] = rx - w - 8.0f;
        out_r[1] = 74.0f;
        out_r[2] = w;
        out_r[3] = fmaxf(wh - 122.0f, 96.0f);
        if (out_has_reset) *out_has_reset = true;
        return true;
    }

    /* Flight / Map / IVA: clean browser-style vertical scrollbar right at the far right edge! */
    float top_y = in_iva ? (mobile ? (16.0f + 34.0f * sc) : 52.0f) : 76.0f;
    out_r[0] = ww - w - (mobile ? (6.0f * sc) : 6.0f);
    out_r[1] = top_y;
    out_r[2] = w;
    out_r[3] = fmaxf(wh - top_y - 18.0f, 96.0f);
    (void)in_map;
    if (out_has_reset) *out_has_reset = true;
    return true;
}

static float ui_scrollbar_y_to_01(const float r[4], bool has_reset, float py, bool *out_hit_reset) {
    float btn_h = has_reset ? fmaxf(r[2], 20.0f) : 0.0f;
    float track_h = has_reset ? (r[3] - btn_h - 4.0f) : r[3];
    if (out_hit_reset) *out_hit_reset = (has_reset && py >= r[1] + track_h + 2.0f);
    float usable = fmaxf(track_h - 6.0f, 1.0f);
    return sim_clampf((py - (r[1] + 3.0f)) / usable, 0.0f, 1.0f);
}

static void ui_apply_scrollbar_value(SimScrollTarget tgt, float y_px, bool allow_reset_btn,
                                     float ww, float wh, bool mobile,
                                     SimVabState *vab, const SimModManager *mods,
                                     SimInteractState *interact, const SimWorld *world,
                                     SimCamera *map_cam, SimIvaState *iva,
                                     bool in_menu, bool in_vab, bool in_crash,
                                     bool in_map, bool in_iva) {
    if (tgt == SB_TGT_MAIN_CAM) {
        float r[4]; bool has_rst = false;
        if (!ui_main_scrollbar_rect(in_menu, in_vab, in_crash, in_map, in_iva, mobile, ww, wh, r, &has_rst)) return;
        bool hit_rst = false;
        float t01 = ui_scrollbar_y_to_01(r, has_rst, y_px, &hit_rst);
        if (allow_reset_btn && hit_rst) {
            if (in_vab)      { sim_vab_focus_selected(vab); }
            else if (in_map) { sim_camera_reset_pan(map_cam); }
            else if (in_iva) { iva->target_pitch_rad = 0.0; iva->look_pitch_rad = 0.0; }
            else             { interact->cam.orbit_pan_y_m = 0.0; interact->cam.free_offset_m.y = 22.0; }
            return;
        }
        if (in_vab) {
            sim_vab_set_cam_y_01(vab, t01);
        } else if (in_map) {
            sim_camera_set_pan_y_01(map_cam, t01);
        } else if (in_iva) {
            double p = 0.75 - (double)t01 * 1.60;
            iva->target_pitch_rad = p;
            iva->look_pitch_rad = p;
        } else {
            sim_cam_ctrl_set_pan_y_01(&interact->cam, world, t01);
        }
    } else if (tgt == SB_TGT_VAB_CAT && in_vab) {
        float cat_r[4], prt_r[4];
        sim_vab_get_list_scrollbars(ww, wh, cat_r, prt_r);
        float t01 = ui_scrollbar_y_to_01(cat_r, false, y_px, NULL);
        sim_vab_set_catalog_scroll_01(vab, mods, wh, t01);
    } else if (tgt == SB_TGT_VAB_PARTS && in_vab) {
        float cat_r[4], prt_r[4];
        sim_vab_get_list_scrollbars(ww, wh, cat_r, prt_r);
        float t01 = ui_scrollbar_y_to_01(prt_r, false, y_px, NULL);
        sim_vab_set_parts_scroll_01(vab, wh, t01);
    }
}

static SimScrollTarget ui_hit_any_scrollbar(float px, float py, float pad_x,
                                            float ww, float wh, bool mobile,
                                            bool in_menu, bool in_vab, bool in_crash,
                                            bool in_map, bool in_iva) {
    if (in_menu || in_crash) return SB_TGT_NONE;
    float mr[4]; bool hr = false;
    if (ui_main_scrollbar_rect(in_menu, in_vab, in_crash, in_map, in_iva, mobile, ww, wh, mr, &hr)) {
        if (px >= mr[0] - pad_x && px <= mr[0] + mr[2] + pad_x &&
            py >= mr[1] - 4.0f  && py <= mr[1] + mr[3] + 4.0f) {
            return SB_TGT_MAIN_CAM;
        }
    }
    if (in_vab) {
        float cat_r[4], prt_r[4];
        sim_vab_get_list_scrollbars(ww, wh, cat_r, prt_r);
        if (px >= cat_r[0] - 4.0f && px <= cat_r[0] + cat_r[2] + 4.0f &&
            py >= cat_r[1]        && py <= cat_r[1] + cat_r[3]) {
            return SB_TGT_VAB_CAT;
        }
        if (px >= prt_r[0] - 4.0f && px <= prt_r[0] + prt_r[2] + 4.0f &&
            py >= prt_r[1]        && py <= prt_r[1] + prt_r[3]) {
            return SB_TGT_VAB_PARTS;
        }
    }
    return SB_TGT_NONE;
}

static bool draw_frame(VkApp *app, const SimCamera *map_cam, SimWorld *world,
                       const SimInteractState *interact, const SimGncState *gnc,
                       const SimModManager *mods, SimVabState *vab,
                       const SimReplaySystem *replay, const SimMenuState *menu,
                       SimIvaState *iva, const SimTouchState *touch, SimViewState *vstate) {
    bool in_menu = sim_menu_is_open(menu);
    bool in_vab  = (!in_menu && vab && vab->open);
    const SimSolarSystem *sys = &world->solar;
    const SimWorldEntity *active_ent = sim_world_active_const(world);
    const SimVessel *vessel = active_ent ? &active_ent->vessel : NULL;
    bool in_iva  = (!in_menu && !in_vab && !(replay && replay->crash.active) &&
                    !vstate->map_view_active && vessel != NULL && iva != NULL &&
                    interact->cam.mode == SIM_CAM_IVA);

    if (vessel) {
        vstate->last_soi_body    = vessel->soi_body;
        vstate->last_focus_pos_m = vessel->pos_m;
        vstate->last_focus_alt_m = vessel->altitude_m;
    } else if (world->site_count > 0) {
        /* Lock camera smoothly to the latest rotating explosion crater after active craft is obliterated */
        const SimSurfaceSite *ls = &world->sites[(world->site_count - 1U) % SIM_WORLD_MAX_SITES];
        if (ls->active && ls->body_idx >= 0 && ls->body_idx < SIM_BODY_COUNT) {
            const SimCelestialBody *sb = &sys->bodies[ls->body_idx];
            double cl = cos(ls->lat_rad);
            Vec3d n_loc = vec3d_make(cl * sin(ls->lon_rad), sin(ls->lat_rad), cl * cos(ls->lon_rad));
            double terr_h = sim_terrain_height_dir_m(ls->body_idx, sb->surface_type, sb->radius_m, n_loc);
            Vec3d up_w = quatd_rotate_vec3(sb->rot_quat, n_loc);
            vstate->last_soi_body    = ls->body_idx;
            vstate->last_focus_pos_m = vec3d_add(sb->pos_m, vec3d_scale(up_w, sb->radius_m + terr_h + 2.0));
            vstate->last_focus_alt_m = 2.0;
        }
    }
    int32_t ref_soi   = (vstate->last_soi_body >= 0 && vstate->last_soi_body < SIM_BODY_COUNT)
                            ? vstate->last_soi_body : SIM_BODY_EARTH;
    Vec3d   ref_pos_m = vstate->last_focus_pos_m;
    double  ref_alt_m = vstate->last_focus_alt_m;
    double  ref_rho = 0.0, ref_patm = 0.0;
    if (vessel) ref_patm = vessel->atmo_pressure_atm;
    else sim_sample_atmosphere(ref_soi, ref_alt_m, &ref_rho, &ref_patm);

    if (app->surface_paused) return true;
    if (app->need_surface_rebuild || !app->surface || !app->swapchain) {
        if (!recreate_surface_and_swapchain(app)) return false;
        if (!app->surface || !app->swapchain) return true;
    }

    uint32_t frame = app->current_frame;
    VK_CHECK(vkWaitForFences(app->device, 1, &app->in_flight[frame], VK_TRUE, UINT64_MAX));

    uint32_t img_idx = 0;
    VkResult acq = vkAcquireNextImageKHR(app->device, app->swapchain, UINT64_MAX,
                                         app->image_available[frame], VK_NULL_HANDLE, &img_idx);
    if (acq == VK_ERROR_SURFACE_LOST_KHR) {
        return recreate_surface_and_swapchain(app);
    } else if (acq == VK_ERROR_OUT_OF_DATE_KHR) {
        return recreate_swapchain(app);
    } else if (acq != VK_SUCCESS && acq != VK_SUBOPTIMAL_KHR) {
        fprintf(stderr, "[Vulkan ERROR] vkAcquireNextImageKHR failed (%d)\n", (int)acq);
        return false;
    }

    float aspect = (app->swapchain_extent.height > 0)
                       ? (float)app->swapchain_extent.width / (float)app->swapchain_extent.height
                       : 1.0f;

    Vec3d cam_pos_m;
    Mat4f view_mat;
    Mat4f iva_view_mat = mat4f_identity();
    Mat4f iva_vp_mat   = mat4f_identity();
    double macro_ref_dist_m;
    double fov_y_deg = map_cam->fov_y_deg;

    if (in_menu) {
        sim_menu_compute_bg_camera(menu, sys, &cam_pos_m, &view_mat);
        macro_ref_dist_m = sys->bodies[SIM_BODY_EARTH].radius_m * 1.62;
    } else if (in_vab) {
        sim_vab_compute_camera(vab, &cam_pos_m, &view_mat);
        macro_ref_dist_m = 1.0e8;
    } else if (replay && replay->crash.active) {
        sim_replay_compute_crash_camera(replay, world, &cam_pos_m, &view_mat);
        macro_ref_dist_m = sys->bodies[ref_soi].radius_m + 50.0;
    } else if (in_iva) {
        fov_y_deg = iva->fov_y_deg;
        sim_iva_compute_camera(iva, world, aspect, &cam_pos_m, &view_mat, &iva_view_mat, &iva_vp_mat);
        macro_ref_dist_m = ref_alt_m + sys->bodies[ref_soi].radius_m;
    } else if (!vstate->map_view_active) {
        if (vessel) {
            sim_cam_ctrl_compute_view(&interact->cam, world, &cam_pos_m, &view_mat);
        } else {
            /* Smooth orbital camera around explosion / impact crater after vessel removal */
            const SimCelestialBody *cb = &sys->bodies[ref_soi];
            Vec3d rel_b = vec3d_sub(ref_pos_m, cb->pos_m);
            Vec3d up_c = (vec3d_len(rel_b) > 10.0) ? vec3d_norm(rel_b) : vec3d_make(0.0, 1.0, 0.0);
            Vec3d pole = quatd_rotate_vec3(cb->rot_quat, vec3d_make(0.0, 1.0, 0.0));
            Vec3d east_c = vec3d_cross(pole, up_c);
            east_c = (vec3d_len(east_c) > 1.0e-5) ? vec3d_norm(east_c) : vec3d_make(1.0, 0.0, 0.0);
            Vec3d north_c = vec3d_norm(vec3d_cross(up_c, east_c));
            Vec3d target_m = vec3d_add(ref_pos_m, vec3d_scale(up_c, 6.0));
            if (!world->solar.paused && world->cam_shake_amp > 0.015) {
                double t = world->solar.sim_time_s;
                double amp = 0.72 * world->cam_shake_amp;
                target_m = vec3d_add(target_m, vec3d_add(vec3d_scale(east_c, sin(t * 51.0) * amp),
                                                         vec3d_scale(up_c,   cos(t * 63.0) * amp)));
            }
            double dist_c = fmax(interact->cam.orbit_dist_m, 42.0);
            double cp = cos(interact->cam.orbit_pitch);
            double sp = sin(fmax(interact->cam.orbit_pitch, 0.12));
            Vec3d off = vec3d_add(vec3d_scale(east_c,  dist_c * cp * sin(interact->cam.orbit_yaw)),
                        vec3d_add(vec3d_scale(up_c,    dist_c * sp),
                                  vec3d_scale(north_c, dist_c * cp * cos(interact->cam.orbit_yaw))));
            cam_pos_m = vec3d_add(target_m, off);
            view_mat = mat4f_look_dir_origin(vec3d_sub(target_m, cam_pos_m), up_c);
        }
        macro_ref_dist_m = ref_alt_m + sys->bodies[ref_soi].radius_m;
    } else {
        cam_pos_m = sim_camera_world_pos(map_cam);
        view_mat = sim_camera_view_mat(map_cam);
        macro_ref_dist_m = map_cam->distance_m;
    }

    double render_scale = 1.0 / fmax(macro_ref_dist_m * 1.0e-3, 1.0);
    SimVertex traj_cpu[SIM_TRAJ_MAX_VERTS];
    SimVertex prev_cpu[SIM_TRAJ_MAX_VERTS];
    uint32_t traj_vcount = 0;
    uint32_t prev_vcount = 0;
    /* Draw orbital trajectory & GNC maneuver preview strictly in MAP mode */
    if (vstate->map_view_active && vessel) {
        traj_vcount = sim_vessel_fill_orbit_lines(vessel, sys, cam_pos_m, render_scale,
                                                  traj_cpu, SIM_TRAJ_MAX_VERTS);
        if (traj_vcount > 0) {
            if (!update_gpu_buffer(app, &app->traj_vb[frame], traj_cpu,
                                   (VkDeviceSize)traj_vcount * sizeof(SimVertex))) {
                return false;
            }
        }
        prev_vcount = sim_gnc_fill_preview_lines(gnc, world, cam_pos_m, render_scale,
                                                 prev_cpu, SIM_TRAJ_MAX_VERTS);
        if (prev_vcount > 0) {
            if (!update_gpu_buffer(app, &app->preview_vb[frame], prev_cpu,
                                   (VkDeviceSize)prev_vcount * sizeof(SimVertex))) {
                return false;
            }
        }
    }

    uint32_t vab_overlay_cnt = 0;
    SimVessel vab_preview_v;
    char vab_preview_name[SIM_VAB_NAME_MAX];
    if (in_vab) {
        sim_vab_build_preview_vessel(vab, &vab_preview_v, vab_preview_name, sizeof(vab_preview_name));
        if (vab->mesh_dirty) {
            craft_vk_rebuild_vessel(&app->craft, &vab_preview_v);
            vab->mesh_dirty = false;
        }
        SimVertex vab_ov[SIM_VAB_MAX_OVERLAY_V];
        vab_overlay_cnt = sim_vab_fill_overlay_lines(vab, vab_ov, SIM_VAB_MAX_OVERLAY_V);
        if (vab_overlay_cnt > 0) {
            if (!update_gpu_buffer(app, &app->vab_overlay_vb[frame], vab_ov,
                                   (VkDeviceSize)vab_overlay_cnt * sizeof(SimVertex))) {
                return false;
            }
        }
    }

    bool draw_hud_now = (in_menu || in_vab || (replay && replay->crash.active) || vstate->show_hud);
    if (draw_hud_now) {
        float ww = (float)app->swapchain_extent.width;
        float wh = (float)app->swapchain_extent.height;
        app->hud.cpu_batch.count = 0;
        app->hud.cpu_batch.nav_rad_px = 0.0f;

        if (in_menu) {
            sim_menu_append_hud(menu, mods, world, &app->hud.cpu_batch, ww, wh);
        } else if (in_vab) {
            sim_vab_append_hud(vab, mods, &app->hud.cpu_batch, ww, wh);
        } else if (in_iva) {
            sim_iva_append_hud(iva, world, gnc, &app->hud.cpu_batch, ww, wh);
            sim_interact_append_hud(interact, world, &app->hud.cpu_batch, ww, wh);
            if (touch && touch->enabled) {
                sim_touch_append_hud(touch, world, iva, &app->hud.cpu_batch, ww, wh, false, true);
            }
            if (menu) sim_menu_append_hud(menu, mods, world, &app->hud.cpu_batch, ww, wh);
        } else {
            if (vessel && !(replay && replay->crash.active)) {
                SimHudUiState ui = {0};
                ui.map_mode      = vstate->map_view_active;
                ui.show_help     = vstate->show_help;
                ui.shadows_on    = vstate->enable_shadows;
                ui.bloom_on      = vstate->enable_bloom;
                ui.mobile_layout = vstate->mobile_layout;
                ui.fps           = vstate->fps;
                const SimWorldEntity *tgt_ent = sim_world_target_const(world);
                if (tgt_ent) {
                    ui.has_target = true;
                    ui.target_dir_w = vec3d_norm(vec3d_sub(tgt_ent->vessel.pos_m, vessel->pos_m));
                } else if (interact->target_body_idx >= 0 && interact->target_body_idx < SIM_BODY_COUNT) {
                    ui.has_target = true;
                    ui.target_dir_w = vec3d_norm(vec3d_sub(sys->bodies[interact->target_body_idx].pos_m, vessel->pos_m));
                }
                sim_hud_gpu_build(&app->hud.cpu_batch, vessel, sys, ww, wh, &ui);
                sim_interact_append_hud(interact, world, &app->hud.cpu_batch, ww, wh);
                sim_gnc_append_hud(gnc, world, &app->hud.cpu_batch, ww, wh);
                if (touch && touch->enabled) {
                    sim_touch_append_hud(touch, world, iva, &app->hud.cpu_batch, ww, wh,
                                         vstate->map_view_active, false);
                }
            }
            if (replay) sim_replay_append_hud(replay, &app->hud.cpu_batch, ww, wh);
            if (menu)   sim_menu_append_hud(menu, mods, world, &app->hud.cpu_batch, ww, wh);
        }

        /* Render accessible browser-style vertical scrollbar in VAB, Flight, Map & IVA! */
        {
            bool in_crash = (replay && replay->crash.active);
            float sr[4]; bool has_rst = false;
            if (ui_main_scrollbar_rect(in_menu, in_vab, in_crash, vstate->map_view_active, in_iva,
                                       vstate->mobile_layout, ww, wh, sr, &has_rst)) {
                float pos01 = 0.5f;
                float tfrac = 0.20f;
                bool center_tick = true;
                char lbl[16] = {0};
                if (in_vab) {
                    pos01 = sim_vab_get_cam_y_01(vab);
                    tfrac = 0.18f;
                    center_tick = false;
                    snprintf(lbl, sizeof(lbl), "%.0fM", vab->cam_height_m);
                } else if (vstate->map_view_active) {
                    pos01 = sim_camera_get_pan_y_01(map_cam);
                    tfrac = 0.22f;
                    snprintf(lbl, sizeof(lbl), "%s", SIM_TR("MAP", "КАР"));
                } else if (in_iva) {
                    pos01 = sim_clampf((float)((0.75 - iva->look_pitch_rad) / 1.60), 0.0f, 1.0f);
                    tfrac = 0.24f;
                    snprintf(lbl, sizeof(lbl), "%+.0f", iva->look_pitch_rad / SIM_DEG2RAD);
                } else {
                    pos01 = sim_cam_ctrl_get_pan_y_01(&interact->cam, world);
                    tfrac = 0.22f;
                    snprintf(lbl, sizeof(lbl), "%+.0fM", interact->cam.orbit_pan_y_m);
                }
                sim_hud_gpu_scrollbar(&app->hud.cpu_batch, sr[0], sr[1], sr[2], sr[3],
                                      pos01, tfrac, vstate->main_sb_active, center_tick, has_rst, lbl);
            }
        }

        if (!sim_hud_vk_upload_batch(&app->hud, frame)) {
            return false;
        }
    } else {
        app->hud.cpu_batch.count = 0;
    }

    /* Sync live TVC active craft (skipped in IVA for 60 FPS V3D!), nearby vessels/particles & terrain */
    if (!in_menu && !in_vab && !vstate->map_view_active) {
        if (in_iva && world->active_idx >= 0 && world->active_idx < (int32_t)SIM_WORLD_MAX_VESSELS) {
            sim_iva_build_geometry(iva, world);
            if (!craft_vk_sync_iva(&app->craft, frame, iva)) return false;
            /* Hide own active exterior rocket during world sync (saves CPU TVC rebuild & GPU draw!) */
            world->entities[world->active_idx].active = false;
            bool ok_w = craft_vk_sync_world(&app->craft, frame, world, cam_pos_m, &view_mat);
            world->entities[world->active_idx].active = true;
            if (!ok_w) return false;
        } else {
            if (!craft_vk_sync_world(&app->craft, frame, world, cam_pos_m, &view_mat)) {
                return false;
            }
        }
        Vec3d ref_surf_vel = vessel ? vessel->surf_vel_mps : vec3d_make(0.0, 0.0, 0.0);
        if (!craft_vk_sync_terrain_vel(&app->craft, frame, sys, ref_soi, ref_pos_m, ref_alt_m,
                                       ref_surf_vel, sys->bodies[SIM_BODY_SUN].pos_m, &app->jobs)) {
            return false;
        }
        if (!craft_vk_sync_scatter(&app->craft, frame, world, ref_soi, ref_pos_m, ref_alt_m)) {
            return false;
        }
    }

    /* Stage 5.0.3: Compact 182 m concrete launchpad seated flush on Earth sphere (visible within 6 km) */
    bool pad_ground_active = (!in_menu && !in_vab && !vstate->map_view_active &&
                              ref_soi == SIM_BODY_EARTH &&
                              ref_alt_m < 4800.0);
    Vec3d pad_pos_m = ref_pos_m;
    Vec3d pad_up = vec3d_make(0.0, 1.0, 0.0);
    Quatd pad_q = quatd_identity();
    if (pad_ground_active) {
        const SimCelestialBody *pb = &sys->bodies[SIM_BODY_EARTH];
        double cl = cos(SIM_EARTH_PAD_LAT_RAD);
        Vec3d pad_n_local = vec3d_make(cl * sin(SIM_EARTH_PAD_LON_RAD),
                                       sin(SIM_EARTH_PAD_LAT_RAD),
                                       cl * cos(SIM_EARTH_PAD_LON_RAD));
        pad_up = quatd_rotate_vec3(pb->rot_quat, pad_n_local);
        /* Smoothly lift pad slightly at high altitude (120..1800 m) to prevent mobile depth-buffer Z-fighting */
        double pad_lift_m = 0.35 + (double)sim_smoothstepf(120.0f, 1800.0f, (float)ref_alt_m) * 2.85;
        Vec3d pad_base_m = vec3d_add(pb->pos_m, vec3d_scale(pad_up, pb->radius_m + pad_lift_m));
        double dist_to_pad_m = vec3d_len(vec3d_sub(ref_pos_m, pad_base_m));
        if (dist_to_pad_m > 6000.0) {
            pad_ground_active = false;
        } else {
            pad_pos_m = pad_base_m;
            Vec3d pole = quatd_rotate_vec3(pb->rot_quat, vec3d_make(0.0, 1.0, 0.0));
            Vec3d pad_east = vec3d_norm(vec3d_cross(pole, pad_up));
            Vec3d pad_north = vec3d_norm(vec3d_cross(pad_up, pad_east));
            pad_q = sim_quatd_from_basis(pad_north, pad_up, pad_east);
        }
    }

    SimCraftShadowUBO shadow_ubo;
    memset(&shadow_ubo, 0, sizeof(shadow_ubo));
    Vec3d shadow_anchor_m = ref_pos_m;
    bool run_vab_shadows = (in_vab && vstate->enable_shadows && vab && vab->part_count > 0);
    bool run_shadows = (!in_menu && !in_vab && !in_iva && !vstate->map_view_active && vstate->enable_shadows && (vessel != NULL || pad_ground_active));
    bool need_ubo_update = (!in_menu && !in_vab && !in_iva && !vstate->map_view_active);
    Vec3d vab_studio_key = vec3d_norm(vec3d_make(0.42, 0.84, 0.36));
    if (in_vab) {
        Vec3d c_org = (vab->mode == SIM_VAB_MODE_SPH) ? vec3d_make(0.0, 2.5, 0.0) : vec3d_make(0.0, 0.0, 0.0);
        double vh = fmax(vab->report.total_height_m, 12.0);
        double vr = fmax(vab->report.max_radius_m, 3.0);
        Vec3d vab_anc = (vab->mode == SIM_VAB_MODE_SPH)
                            ? vec3d_make(0.0, 2.5, vh * 0.42)
                            : vec3d_make(0.0, vh * 0.44, 0.0);
        double vab_ext = fmax(vh * 0.62, vr * 4.2);
        if (vab_ext < 22.0) vab_ext = 22.0;
        if (vab_ext > 95.0) vab_ext = 95.0;
        sim_shadow_build_matrices_ex(vab_studio_key, vab_anc, c_org, vab_preview_v.att,
                                     vec3d_make(0.0, 0.0, 0.0), quatd_identity(),
                                     false, vec3d_make(0.0, 0.0, 0.0), quatd_identity(),
                                     vab_ext, 240.0, &shadow_ubo,
                                     &app->craft.shadow_light_eye_m, &app->craft.shadow_light_vp);
        if (!craft_vk_update_shadows(&app->craft, frame, &shadow_ubo)) {
            return false;
        }
    } else if (need_ubo_update) {
        Vec3d sh_pos = vessel ? vessel->pos_m : pad_pos_m;
        Quatd sh_att = vessel ? vessel->att   : pad_q;
        Vec3d sun_dir_s = vec3d_norm(vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, sh_pos));
        Vec3d anchor_m = sh_pos;
        bool chute_out = (vessel && (vessel->chute_state == SIM_CHUTE_REEFED ||
                                     vessel->chute_state == SIM_CHUTE_DEPLOYED ||
                                     vessel->chute_state == SIM_CHUTE_COLLAPSING));
        if (vessel) {
            double active_h = vessel->bp.stage_top_y_m[vessel->bp.stage_count - 1] - sim_vessel_active_bottom_y(vessel);
            Vec3d nose_s = quatd_rotate_vec3(vessel->att, vec3d_make(0.0, 1.0, 0.0));
            anchor_m = vec3d_add(vessel->pos_m, vec3d_scale(nose_s, active_h * 0.35));
            if (chute_out && vec3d_len(vessel->chute_dir_w) > 0.5) {
                /* Center shadow frustum between capsule & giant 27 m canopy so canopy casts crisp shadows! */
                anchor_m = vec3d_add(anchor_m, vec3d_scale(vec3d_norm(vessel->chute_dir_w), 12.0 * vessel->chute_deploy));
            }
            if (vessel->altitude_m < 140.0) {
                Vec3d up_s = vec3d_norm(vessel->rel_pos_m);
                anchor_m = vec3d_sub(anchor_m, vec3d_scale(up_s, vessel->altitude_m * 0.45));
            }
        }
        shadow_anchor_m = anchor_m;

        bool has_ter = (app->craft.terrain_patch.valid && app->craft.terrain_index_count[frame] > 0 &&
                        app->craft.terrain_patch.body_idx >= 0 && app->craft.terrain_patch.body_idx < SIM_BODY_COUNT);
        Vec3d ter_pos_m = pad_pos_m;
        Quatd ter_q     = pad_q;
        if (has_ter) {
            const SimCelestialBody *tb = &sys->bodies[app->craft.terrain_patch.body_idx];
            sim_terrain_patch_basis(tb, app->craft.terrain_patch.anchor_dir_local, &ter_pos_m, &ter_q, NULL);
        }

        double low_ext = (vessel && vessel->altitude_m < 160.0)
                             ? fmax(chute_out ? 86.0 : 64.0, vessel->altitude_m * 1.15)
                             : (chute_out ? 76.0 : 52.0);
        if (low_ext > 155.0) low_ext = 155.0;
        double sh_ext  = pad_ground_active ? fmax(115.0, low_ext) : low_ext;
        double sh_span = (pad_ground_active || chute_out || (vessel && vessel->altitude_m < 160.0)) ? 540.0 : 240.0;

        sim_shadow_build_matrices_ex(sun_dir_s, anchor_m, sh_pos, sh_att,
                                     pad_pos_m, pad_q, has_ter, ter_pos_m, ter_q,
                                     sh_ext, sh_span, &shadow_ubo,
                                     &app->craft.shadow_light_eye_m, &app->craft.shadow_light_vp);
        shadow_ubo.plume_light_ves[3] = (run_shadows && has_ter && (!vessel || vessel->altitude_m < 160.0)) ? 1.0f : 0.0f;

        /* Dynamic Engine Fire Point-Light (illuminates launchpad, lunar craters & lower rocket skirt!) */
        if (vessel && vessel->current_thrust_n > 10.0) {
            float t_fl = (float)vstate->real_time_s;
            float flick = 0.90f + 0.10f * sinf(t_fl * 64.0f) + 0.06f * cosf(t_fl * 117.0f);
            float thr_f = sim_clampf((float)vessel->throttle, 0.15f, 1.0f);
            float p_f   = sim_clampf((float)ref_patm, 0.0f, 1.0f);
            bool has_srb = false;
            uint8_t dom_fuel = 0U;
            for (int pi = 0; pi < vessel->bp.part_count; ++pi) {
                const SimPartSpec *pp = &vessel->bp.parts[pi];
                if (pp->stage_idx == vessel->current_stage) {
                    if (pp->type == SIM_PART_BOOSTER) { has_srb = true; dom_fuel = 3U; break; }
                    if (pp->type == SIM_PART_ENGINE && pp->thrust_vac_n > 1.0) {
                        dom_fuel = sim_craft_classify_fuel(vessel, pp, false);
                    }
                }
            }
            Vec3d nose_w = quatd_rotate_vec3(vessel->att, vec3d_make(0.0, 1.0, 0.0));
            Vec3d pl_w   = vec3d_sub(vessel->pos_m, vec3d_scale(nose_w, 3.8));
            double scale_t = fmin(sqrt(vessel->current_thrust_n / 1.5e6), 2.2);
            float pl_int = (float)(1.35 + 1.45 * scale_t) * thr_f * flick * (has_srb ? 1.25f : 1.0f);
            float pl_rad = (float)(32.0 + 38.0 * scale_t) * (0.65f + 0.35f * thr_f);

            Vec3d pl_pad = quatd_rotate_vec3(sim_quatd_conj(pad_q), vec3d_sub(pl_w, pad_pos_m));
            Vec3d pl_ter = quatd_rotate_vec3(sim_quatd_conj(ter_q), vec3d_sub(pl_w, ter_pos_m));
            shadow_ubo.plume_light_pad[0] = (float)pl_pad.x;
            shadow_ubo.plume_light_pad[1] = (float)pl_pad.y;
            shadow_ubo.plume_light_pad[2] = (float)pl_pad.z;
            shadow_ubo.plume_light_pad[3] = pl_int;
            shadow_ubo.plume_light_ter[0] = (float)pl_ter.x;
            shadow_ubo.plume_light_ter[1] = (float)pl_ter.y;
            shadow_ubo.plume_light_ter[2] = (float)pl_ter.z;
            shadow_ubo.plume_light_ter[3] = pl_rad;
            shadow_ubo.plume_light_ves[0] = 0.0f;
            shadow_ubo.plume_light_ves[1] = -3.8f;
            shadow_ubo.plume_light_ves[2] = 0.0f;
            /* Propellant-accurate dynamic engine illumination on launchpad, legs & terrain! */
            if (dom_fuel == 4U) {
                shadow_ubo.plume_color[0] = 0.28f; shadow_ubo.plume_color[1] = 0.76f; shadow_ubo.plume_color[2] = 1.00f;
            } else if (dom_fuel == 1U) {
                shadow_ubo.plume_color[0] = sim_lerpf(0.65f, 0.92f, p_f);
                shadow_ubo.plume_color[1] = sim_lerpf(0.62f, 0.68f, p_f);
                shadow_ubo.plume_color[2] = sim_lerpf(1.00f, 0.96f, p_f);
            } else if (dom_fuel == 2U || dom_fuel == 5U) {
                shadow_ubo.plume_color[0] = sim_lerpf(0.55f, 0.84f, p_f);
                shadow_ubo.plume_color[1] = sim_lerpf(0.78f, 0.82f, p_f);
                shadow_ubo.plume_color[2] = 1.00f;
            } else {
                float warm = has_srb ? 1.0f : fmaxf(p_f, 0.35f);
                shadow_ubo.plume_color[0] = sim_lerpf(0.68f, 1.00f, warm);
                shadow_ubo.plume_color[1] = sim_lerpf(0.76f, has_srb ? 0.78f : 0.56f, warm);
                shadow_ubo.plume_color[2] = sim_lerpf(1.00f, has_srb ? 0.42f : 0.16f, warm);
            }
        }

        /* Evaluate real 3D planetary eclipse (Earth->Moon Blood Moon, Jupiter->Io/Europa, Moon->Earth!) */
        float ec_rgb[3] = { 1.0f, 1.0f, 1.0f };
        float ec_vis = sim_solar_eval_eclipse(sys, ref_soi, ref_pos_m, ec_rgb);
        shadow_ubo.eclipse_light[0] = ec_rgb[0];
        shadow_ubo.eclipse_light[1] = ec_rgb[1];
        shadow_ubo.eclipse_light[2] = ec_rgb[2];
        shadow_ubo.eclipse_light[3] = ec_vis;

        if (!craft_vk_update_shadows(&app->craft, frame, &shadow_ubo)) {
            return false;
        }
    }

    VK_CHECK(vkResetFences(app->device, 1, &app->in_flight[frame]));
    VkCommandBuffer cmd = app->cmd_buffers[frame];
    VK_CHECK(vkResetCommandBuffer(cmd, 0));

    VkCommandBufferBeginInfo cbi = {0};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    VK_CHECK(vkBeginCommandBuffer(cmd, &cbi));

    if (run_vab_shadows) {
        craft_vk_record_shadow_pass(&app->craft, cmd, &shadow_ubo, false);
    } else if (run_shadows) {
        craft_vk_record_shadow_pass_world(&app->craft, cmd, frame, &shadow_ubo, world, shadow_anchor_m, pad_ground_active);
    }

    VkClearValue clears[2];
    clears[0].color.float32[0] = in_vab ? 0.16f : 0.0f;
    clears[0].color.float32[1] = in_vab ? 0.26f : 0.0f;
    clears[0].color.float32[2] = in_vab ? 0.42f : 0.0f;
    clears[0].color.float32[3] = 1.0f;
    clears[1].depthStencil.depth = 1.0f;
    clears[1].depthStencil.stencil = 0;

    VkRenderPassBeginInfo rpbi = {0};
    rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpbi.renderPass = app->hdr_render_pass;
    rpbi.framebuffer = app->hdr_fb[frame];
    rpbi.renderArea.offset.x = 0;
    rpbi.renderArea.offset.y = 0;
    rpbi.renderArea.extent = app->swapchain_extent;
    rpbi.clearValueCount = 2;
    rpbi.pClearValues = clears;

    vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp = {0};
    vp.x = 0.0f; vp.y = 0.0f;
    vp.width = (float)app->swapchain_extent.width;
    vp.height = (float)app->swapchain_extent.height;
    vp.minDepth = 0.0f; vp.maxDepth = 1.0f;
    vkCmdSetViewport(cmd, 0, 1, &vp);

    VkRect2D sc = {0};
    sc.offset.x = 0; sc.offset.y = 0;
    sc.extent = app->swapchain_extent;
    vkCmdSetScissor(cmd, 0, 1, &sc);

    /* ========================================================================
     * LAYER 1: DEEP-SPACE SKY + CPU-FRUSTUM-CULLED LOD PLANETS + CLOUDS + ATMO
     * ======================================================================== */
    const double macro_near = 0.25;
    const double macro_far = 250000.0;
    Mat4f proj_macro = mat4f_perspective_vk((float)(fov_y_deg * SIM_DEG2RAD), aspect,
                                            (float)macro_near, (float)macro_far);
    Mat4f vp_macro = mat4f_mul(proj_macro, view_mat);
    vstate->last_cam_pos_m    = cam_pos_m;
    vstate->last_view_mat     = view_mat;
    vstate->last_vp_macro     = vp_macro;
    vstate->last_render_scale = render_scale;
    vstate->last_fov_rad      = fov_y_deg * SIM_DEG2RAD;

    SimFrustum macro_frustum;
    sim_frustum_from_view(&macro_frustum, &view_mat, fov_y_deg * SIM_DEG2RAD, (double)aspect,
                          macro_near, macro_far);

    Vec3d sun_pos_m = sys->bodies[SIM_BODY_SUN].pos_m;
    double sim_days = sys->sim_time_s / SIM_DAY_S;

    /* 1a. v8.0 NextGen Deep-Space 4-Layer Spectral Starfield + Volumetric Milky Way + Nebulae */
    if (!in_vab) {
        float star_vis = 1.0f;
        float atmo_twinkle = 0.0f;
        float mw_strength = 0.96f;
        float star_exp = 1.08f;

        Vec3d sun_w = vec3d_norm(vec3d_sub(sun_pos_m, cam_pos_m));
        Vec3d cam_fwd_w = vec3d_make(-(double)view_mat.m[2], -(double)view_mat.m[6], -(double)view_mat.m[10]);

        if (!vstate->map_view_active) {
            const SimCelestialBody *sb = &sys->bodies[ref_soi];
            Vec3d rel_cam = vec3d_sub(cam_pos_m, sb->pos_m);
            double cam_alt = vec3d_len(rel_cam) - sb->radius_m;
            Vec3d up_c = vec3d_norm(rel_cam);
            float sun_el = (float)vec3d_dot(up_c, sun_w);

            if (vstate->show_atmosphere) {
                double cam_rho = 0.0, cam_p = 0.0;
                sim_sample_atmosphere(ref_soi, cam_alt, &cam_rho, &cam_p);
                if (cam_p > 1.0e-5) {
                    float day_bright = sim_smoothstepf(-0.18f, 0.14f, sun_el);
                    float sky_glare  = sim_clampf((float)cam_p * 8.5f * day_bright, 0.0f, 1.0f);
                    star_vis = 1.0f - sky_glare;
                    /* Gentle atmospheric star scintillation ONLY inside night/twilight atmosphere */
                    atmo_twinkle = sim_clampf((float)cam_p * 1.35f, 0.0f, 1.0f) * star_vis;
                    /* Light pollution / airglow softens faint Milky Way slightly near sea level */
                    mw_strength *= (1.0f - 0.35f * sim_clampf((float)cam_p, 0.0f, 1.0f));
                }
            }

            /* Realistic Camera Eye Adaptation: subtle star dimming when looking into Sun or bright sunlit lunar ground */
            float sun_look = sim_smoothstepf(0.70f, 0.99f, (float)vec3d_dot(cam_fwd_w, sun_w));
            float sunlit_close = (cam_alt < sb->radius_m * 0.25 && sun_el > 0.05f)
                                     ? (sim_smoothstepf(0.05f, 0.45f, sun_el) * 0.26f)
                                     : 0.0f;
            float glare_adapt = sim_clampf(1.0f - 0.58f * sun_look - sunlit_close, 0.24f, 1.0f);
            star_exp *= glare_adapt;
            mw_strength *= sim_clampf(1.0f - 0.72f * sun_look - sunlit_close * 1.15f, 0.12f, 1.0f);
        }

        float tan_half_fov = tanf((float)(fov_y_deg * 0.5 * SIM_DEG2RAD));
        SimSkyPush spc = {0};
        spc.cam_right[0]  = view_mat.m[0];  spc.cam_right[1]  = view_mat.m[4];  spc.cam_right[2]  = view_mat.m[8];
        spc.cam_right[3]  = aspect * tan_half_fov;
        spc.cam_up[0]     = view_mat.m[1];  spc.cam_up[1]     = view_mat.m[5];  spc.cam_up[2]     = view_mat.m[9];
        spc.cam_up[3]     = tan_half_fov;
        spc.cam_fwd[0]    = (float)cam_fwd_w.x; spc.cam_fwd[1] = (float)cam_fwd_w.y; spc.cam_fwd[2] = (float)cam_fwd_w.z;
        spc.cam_fwd[3]    = star_vis;
        spc.sun_dir[0]    = (float)sun_w.x; spc.sun_dir[1]    = (float)sun_w.y; spc.sun_dir[2]    = (float)sun_w.z;
        spc.sun_dir[3]    = mw_strength;
        spc.sky_params[0] = (float)vstate->real_time_s;
        spc.sky_params[1] = atmo_twinkle;
        spc.sky_params[2] = 0.88f; /* Refined deep-space H-II / reflection nebulae intensity */
        spc.sky_params[3] = star_exp;

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_sky);
        vkCmdPushConstants(cmd, app->sky_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimSkyPush), &spc);
        vkCmdDraw(cmd, 3, 1, 0, 0);
    }

    BodySortEntry order[SIM_BODY_COUNT];
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        order[i].body_idx = i;
        order[i].dist_m = vec3d_len(vec3d_sub(sys->bodies[i].pos_m, cam_pos_m));
    }
    qsort(order, SIM_BODY_COUNT, sizeof(BodySortEntry), compare_bodies_back_to_front);

    Vec3f beacon_pos[SIM_BODY_COUNT];
    float beacon_rad[SIM_BODY_COUNT];
    int beacon_count = 0;

    int32_t vis_bodies = 0;
    int32_t culled_bodies = 0;

    for (int k = 0; !in_vab && k < SIM_BODY_COUNT; ++k) {
        int32_t idx = order[k].body_idx;
        const SimCelestialBody *b = &sys->bodies[idx];
        const SimAtmoConfig *ac = &app->body_atmo[idx];
        Vec3d rel_m = vec3d_sub(b->pos_m, cam_pos_m);
        double dist_m = order[k].dist_m;
        if (dist_m < 1.0) continue;

        double dist_r = dist_m * render_scale;
        double rad_r = b->radius_m * render_scale;
        double true_rad_r = rad_r;

        /* When landed/low in a negative-elevation basin (e.g. Moon mare at -1100 m), keep the Layer 1
         * macro sphere safely below the local 3D CDLOD basin floor so it NEVER pokes up as a smooth white
         * wall behind the 3D horizon; smoothly restores to exact 1:1 mean radius above 18 km! */
        if (!vstate->map_view_active && idx == ref_soi && sim_body_is_solid(b->surface_type) &&
            ref_alt_m < 18000.0 && app->craft.terrain_patch.valid) {
            double basin_dip_m = fmax(0.0, -(vessel ? vessel->ground_height_m : 0.0)) + 260.0;
            if (basin_dip_m > 2800.0) basin_dip_m = 2800.0;
            double dip_w = 1.0 - (double)sim_smoothstepf(4500.0f, 18000.0f, (float)ref_alt_m);
            rad_r = (b->radius_m - basin_dip_m * dip_w) * render_scale;
        }

        double eff_dist_r = dist_r;
        double eff_rad_r = rad_r;
        Vec3d dir = vec3d_scale(rel_m, 1.0 / dist_m);
        if (dist_r > 70000.0) {
            double log_excess = log10(dist_r / 70000.0);
            double clamped = 70000.0 + log_excess * 14000.0;
            if (clamped > 180000.0) clamped = 180000.0;
            eff_rad_r = rad_r * (clamped / dist_r);
            eff_dist_r = clamped;
        }

        if (vstate->map_view_active && vstate->visual_scale_mode) {
            double min_ang = (idx == SIM_BODY_SUN) ? 0.018 : ((b->parent_idx == SIM_BODY_SUN) ? 0.011 : 0.005);
            double min_rad = eff_dist_r * min_ang;
            if (eff_rad_r < min_rad) eff_rad_r = min_rad;
        }

        Vec3d pos_r = vec3d_scale(dir, eff_dist_r);
        double angular_rad = eff_rad_r / eff_dist_r;

        /* CPU Frustum Culling (accounts for atmosphere shell & Saturn rings!) */
        double bound_r = eff_rad_r;
        if (ac->enabled && vstate->show_atmosphere) {
            double a_rad = ((dist_r > 70000.0) ? eff_rad_r : true_rad_r) * (double)ac->outer_radius_ratio;
            if (a_rad > bound_r) bound_r = a_rad;
        }
        if (b->has_rings) {
            double ring_r = eff_rad_r * (double)b->ring_outer_r;
            if (ring_r > bound_r) bound_r = ring_r;
        }
        if (!sim_frustum_sphere_visible(&macro_frustum, pos_r, bound_r)) {
            culled_bodies++;
            continue;
        }
        vis_bodies++;

        /* Dynamic 3-Level Planet Mesh LOD Selection by Screen Angular Size */
        int lod = 2;
        if (angular_rad > 0.14 || (!vstate->map_view_active && idx == ref_soi && angular_rad > 0.05)) {
            lod = 0; /* LOD0: 64x32 */
        } else if (angular_rad > 0.025) {
            lod = 1; /* LOD1: 32x16 */
        }
        if (idx == ref_soi) {
            vstate->last_soi_lod = lod;
        }

        if (vstate->map_view_active && !vstate->visual_scale_mode && vstate->show_beacons && angular_rad < 0.0045) {
            beacon_pos[beacon_count].x = (float)pos_r.x;
            beacon_pos[beacon_count].y = (float)pos_r.y;
            beacon_pos[beacon_count].z = (float)pos_r.z;
            beacon_rad[beacon_count] = (float)(eff_dist_r * 0.0075);
            beacon_count++;
        }

        Mat4f t_mat = mat4f_translate((float)pos_r.x, (float)pos_r.y, (float)pos_r.z);
        Mat4f r_mat = sim_mat4f_from_quatd(b->rot_quat);
        Mat4f tr_mat = mat4f_mul(t_mat, r_mat);
        Mat4f planet_model = mat4f_mul(tr_mat, mat4f_scale((float)eff_rad_r, (float)eff_rad_r, (float)eff_rad_r));
        Mat4f planet_mvp = mat4f_mul(vp_macro, planet_model);

        Quatd inv_q = sim_quatd_conj(b->rot_quat);
        Vec3d sun_dir_w = (idx == SIM_BODY_SUN)
                              ? vec3d_make(0.0, 1.0, 0.0)
                              : vec3d_norm(vec3d_sub(sun_pos_m, b->pos_m));
        Vec3d sun_dir_l = quatd_rotate_vec3(inv_q, sun_dir_w);

        double eff_cam_radii = dist_r / fmax(true_rad_r, 1.0e-6);
        if (eff_cam_radii > 200.0) eff_cam_radii = 200.0;
        if (eff_cam_radii < 1.00001) eff_cam_radii = 1.00001;
        Vec3d cam_dir_w = vec3d_scale(dir, -1.0);
        Vec3d cam_local = vec3d_scale(quatd_rotate_vec3(inv_q, cam_dir_w), eff_cam_radii);

        /* 1b. Planet Surface (2K HD Albedo + Pre-Baked Normal Map + Smooth Close-Up Detail + Limb Rayleigh) */
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_planet);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->planet_pipe_layout,
                                0, 1, &app->body_desc_sets[idx], 0, NULL);

        SimPlanetPush ppc = {0};
        memcpy(ppc.mvp, planet_mvp.m, sizeof(ppc.mvp));
        ppc.light_dir[0] = (float)sun_dir_l.x;
        ppc.light_dir[1] = (float)sun_dir_l.y;
        ppc.light_dir[2] = (float)sun_dir_l.z;
        ppc.light_dir[3] = vstate->low_ambient ? 0.004f : 0.018f;
        ppc.cam_pos[0] = (float)cam_local.x;
        ppc.cam_pos[1] = (float)cam_local.y;
        ppc.cam_pos[2] = (float)cam_local.z;
        ppc.cam_pos[3] = planet_shader_surface_mode((SimBodyId)idx);
        ppc.atmo_tint[0] = ac->enabled ? ac->rayleigh_rgb[0] : 0.0f;
        ppc.atmo_tint[1] = ac->enabled ? ac->rayleigh_rgb[1] : 0.0f;
        ppc.atmo_tint[2] = ac->enabled ? ac->rayleigh_rgb[2] : 0.0f;
        ppc.atmo_tint[3] = (ac->enabled && vstate->show_atmosphere) ? ac->intensity : 0.0f;
        bool low_alt_soi = (!vstate->map_view_active && idx == ref_soi && ref_alt_m < SIM_TERRAIN_ACTIVE_ALT_M);

        float body_ec_rgb[3] = { 1.0f, 1.0f, 1.0f };
        float body_ec_vis = 1.0f;
        if (idx == SIM_BODY_SUN) {
            ppc.aux_params[0] = (float)fmod(vstate->real_time_s * 0.025, 100.0);
            ppc.aux_params[1] = 0.0f;
        } else {
            Vec3d ec_sample_p = (idx == ref_soi && !vstate->map_view_active) ? ref_pos_m : b->pos_m;
            body_ec_vis = sim_solar_eval_eclipse(sys, idx, ec_sample_p, body_ec_rgb);
            /* Encode Blood-Moon (Earth atmospheric refraction) as negative [-1..0) in aux_params[0] */
            bool is_blood = (body_ec_vis < 0.99f && body_ec_rgb[0] > body_ec_rgb[2] * 2.5f);
            ppc.aux_params[0] = is_blood ? -(1.0f - body_ec_vis) : body_ec_vis;
            bool terrain_covers = (low_alt_soi && ref_alt_m < 3500.0);
            ppc.aux_params[1] = (vstate->enable_detail && !terrain_covers) ? 1.0f : -1.0f;
        }
        SimCloudConfig cl_cfg = sim_clouds_config_for_body((SimBodyId)idx);
        float drift_u0 = (cl_cfg.layer_count > 0)
                             ? sim_clouds_eval_drift_u(sim_days, vstate->real_time_s, ac->cloud_speed, cl_cfg.layers[0].speed_mul)
                             : 0.0f;

        ppc.aux_params[2] = vstate->enable_bump ? ac->bump_strength : 0.0f;
        /* Pack live Earth cloudDriftU into aux_params[3] (1.0 + drift_u0) so planet.frag cloud shadows match 1:1! */
        if (vstate->show_clouds_lights && idx == SIM_BODY_EARTH) {
            ppc.aux_params[3] = 1.0f + drift_u0;
        } else {
            ppc.aux_params[3] = vstate->show_clouds_lights ? ac->night_strength : 0.0f;
        }

        vkCmdPushConstants(cmd, app->planet_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimPlanetPush), &ppc);
        draw_mesh_cmd(cmd, &app->planet_lod[lod]);

        /* 1c. v8.0-S4 Multi-Layer Volumetric Parallax 3D Clouds (Cumulus + High Cirrus, visible right from 0 m pad!) */
        if (vstate->show_clouds_lights && cl_cfg.layer_count > 0 && angular_rad > 0.004) {
            /* Sort back-to-front relative to camera altitude: from ground draw Cirrus(1) then Cumulus(0); from orbit draw 0 then 1! */
            bool cam_below_top = (cl_cfg.layer_count > 1 && eff_cam_radii < (double)cl_cfg.layers[1].alt_ratio);
            int l_start = cam_below_top ? (cl_cfg.layer_count - 1) : 0;
            int l_step  = cam_below_top ? -1 : 1;
            int cl_lod  = (low_alt_soi && ref_alt_m < 30000.0) ? 1 : lod;

            for (int li = 0; li < cl_cfg.layer_count; ++li) {
                int lidx = l_start + li * l_step;
                const SimCloudLayer *ly = &cl_cfg.layers[lidx];
                if (!ly->enabled || ly->opacity <= 0.01f) continue;

                float cloud_ratio = ly->alt_ratio;
                double cloud_rad_r = ((dist_r > 70000.0) ? eff_rad_r : true_rad_r) * (double)cloud_ratio;
                Mat4f cloud_model = mat4f_mul(tr_mat, mat4f_scale((float)cloud_rad_r, (float)cloud_rad_r, (float)cloud_rad_r));
                Mat4f cloud_mvp = mat4f_mul(vp_macro, cloud_model);

                bool inside_clouds = (eff_cam_radii < (double)cloud_ratio);
                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                  inside_clouds ? app->pipeline_clouds_inner : app->pipeline_clouds);
                vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->planet_pipe_layout,
                                        0, 1, &app->body_desc_sets[idx], 0, NULL);

                SimPlanetPush cpc = ppc;
                memcpy(cpc.mvp, cloud_mvp.m, sizeof(cpc.mvp));
                cpc.cam_pos[3]    = cloud_ratio;
                cpc.atmo_tint[3]  = 0.04f + 0.96f * body_ec_vis; /* Eclipse illumination */
                cpc.aux_params[0] = sim_clouds_eval_drift_u(sim_days, vstate->real_time_s, ac->cloud_speed, ly->speed_mul);
                cpc.aux_params[1] = ly->opacity;
                cpc.aux_params[2] = ly->kind;
                cpc.aux_params[3] = ly->parallax_thick;
                vkCmdPushConstants(cmd, app->planet_pipe_layout,
                                   VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                   0, sizeof(SimPlanetPush), &cpc);
                draw_mesh_cmd(cmd, &app->planet_lod[cl_lod]);
            }
        }

        /* 1d. Physical Rayleigh + Mie Atmosphere Shell (LOD1 + 2-step sky when Alt < 50 km) */
        if (ac->enabled && vstate->show_atmosphere && angular_rad > 0.003) {
            float atmo_r = (float)(((dist_r > 70000.0) ? eff_rad_r : true_rad_r) * (double)ac->outer_radius_ratio);
            Mat4f atmo_model = mat4f_mul(tr_mat, mat4f_scale(atmo_r, atmo_r, atmo_r));
            Mat4f atmo_mvp = mat4f_mul(vp_macro, atmo_model);

            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_atmo);
            SimAtmoPush apc = {0};
            memcpy(apc.mvp, atmo_mvp.m, sizeof(apc.mvp));
            apc.light_dir[0] = (float)sun_dir_l.x;
            apc.light_dir[1] = (float)sun_dir_l.y;
            apc.light_dir[2] = (float)sun_dir_l.z;
            apc.light_dir[3] = ac->mie_g;
            apc.cam_pos[0] = (float)cam_local.x;
            apc.cam_pos[1] = (float)cam_local.y;
            apc.cam_pos[2] = (float)cam_local.z;
            apc.cam_pos[3] = ac->outer_radius_ratio;
            apc.rayleigh[0] = ac->rayleigh_rgb[0];
            apc.rayleigh[1] = ac->rayleigh_rgb[1];
            apc.rayleigh[2] = ac->rayleigh_rgb[2];
            apc.rayleigh[3] = ac->scale_height;
            apc.mie_params[0] = ac->mie_rgb[0];
            apc.mie_params[1] = ac->mie_rgb[1];
            apc.mie_params[2] = ac->mie_rgb[2];
            apc.mie_params[3] = ac->intensity * (0.04f + 0.96f * body_ec_vis);

            vkCmdPushConstants(cmd, app->atmo_pipe_layout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(SimAtmoPush), &apc);
            draw_mesh_cmd(cmd, &app->atmo_lod[(lod == 0 && !low_alt_soi) ? 0 : 1]);
        }

        if (b->has_rings) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_unlit_solid);
            SimUnlitPush rpc = {0};
            memcpy(rpc.mvp, planet_mvp.m, sizeof(rpc.mvp));
            rpc.light_dir[0] = (float)sun_dir_l.x;
            rpc.light_dir[1] = (float)sun_dir_l.y;
            rpc.light_dir[2] = (float)sun_dir_l.z;
            rpc.light_dir[3] = 1.0f;
            rpc.tint[0] = 1.05f; rpc.tint[1] = 1.02f; rpc.tint[2] = 0.96f; rpc.tint[3] = 1.0f;
            vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(SimUnlitPush), &rpc);
            draw_mesh_cmd(cmd, &app->saturn_rings_mesh);
        }
    }
    vstate->last_visible_bodies = vis_bodies;
    vstate->last_culled_bodies = culled_bodies;

    /* 1e. Planet Orbits, Map Beacons & Live Vessel Trajectory */
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_unlit_lines);

    if (vstate->show_orbits && vstate->map_view_active) {
        for (int i = 0; i < SIM_BODY_COUNT; ++i) {
            const SimCelestialBody *b = &sys->bodies[i];
            if (b->parent_idx < 0 || app->orbit_meshes[i].index_count == 0) continue;
            double a_render = b->a_m * render_scale;
            if (a_render < 6.0 || a_render > 140000.0) continue;
            const SimCelestialBody *p = &sys->bodies[b->parent_idx];
            Vec3d p_rel = vec3d_scale(vec3d_sub(p->pos_m, cam_pos_m), render_scale);
            if (vec3d_len(p_rel) > 190000.0) continue;
            if (!sim_frustum_sphere_visible(&macro_frustum, p_rel, a_render * (1.0 + b->ecc))) continue;

            Mat4f mvp = mat4f_mul(vp_macro, mat4f_mul(
                mat4f_translate((float)p_rel.x, (float)p_rel.y, (float)p_rel.z),
                mat4f_scale((float)a_render, (float)a_render, (float)a_render)));
            SimUnlitPush upc = {0};
            memcpy(upc.mvp, mvp.m, sizeof(upc.mvp));
            upc.tint[0] = 1.0f; upc.tint[1] = 1.0f; upc.tint[2] = 1.0f; upc.tint[3] = 1.0f;
            vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(SimUnlitPush), &upc);
            draw_mesh_cmd(cmd, &app->orbit_meshes[i]);
        }
    }

    if (traj_vcount > 0) {
        SimUnlitPush upc = {0};
        memcpy(upc.mvp, vp_macro.m, sizeof(upc.mvp));
        upc.tint[0] = 1.0f; upc.tint[1] = 1.0f; upc.tint[2] = 1.0f; upc.tint[3] = 1.0f;
        vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        VkDeviceSize off0 = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &app->traj_vb[frame].buffer, &off0);
        vkCmdDraw(cmd, traj_vcount, 1, 0, 0);
    }

    if (prev_vcount > 0) {
        SimUnlitPush upc = {0};
        memcpy(upc.mvp, vp_macro.m, sizeof(upc.mvp));
        upc.tint[0] = 1.0f; upc.tint[1] = 1.0f; upc.tint[2] = 1.0f; upc.tint[3] = 1.0f;
        vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        VkDeviceSize off0 = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &app->preview_vb[frame].buffer, &off0);
        vkCmdDraw(cmd, prev_vcount, 1, 0, 0);
    }

    if (vstate->map_view_active) {
        /* Draw beacons for ALL active vessels & debris in SimWorld */
        for (uint32_t ei = 0; ei < SIM_WORLD_MAX_VESSELS; ++ei) {
            const SimWorldEntity *we = &world->entities[ei];
            if (!we->active) continue;
            Vec3d vrel = vec3d_scale(vec3d_sub(we->vessel.pos_m, cam_pos_m), render_scale);
            double vd = vec3d_len(vrel);
            if (vd <= 1.0 || vd >= 200000.0) continue;
            if (!sim_frustum_sphere_visible(&macro_frustum, vrel, vd * 0.02)) continue;
            bool is_act = ((int32_t)ei == world->active_idx);
            bool is_tgt = ((int32_t)ei == world->target_idx);
            float brad = (float)(vd * (is_act ? 0.012 : (is_tgt ? 0.010 : 0.0075)));
            Mat4f mvp = mat4f_mul(vp_macro, mat4f_mul(
                mat4f_translate((float)vrel.x, (float)vrel.y, (float)vrel.z),
                mat4f_scale(brad, brad, brad)));
            SimUnlitPush upc = {0};
            memcpy(upc.mvp, mvp.m, sizeof(upc.mvp));
            if (is_act) {
                upc.tint[0] = 0.25f; upc.tint[1] = 1.00f; upc.tint[2] = 0.45f;
            } else if (is_tgt) {
                upc.tint[0] = 1.00f; upc.tint[1] = 0.35f; upc.tint[2] = 0.78f;
            } else if (we->kind == SIM_ENTITY_VESSEL) {
                upc.tint[0] = 0.36f; upc.tint[1] = 0.84f; upc.tint[2] = 1.00f;
            } else {
                upc.tint[0] = 0.62f; upc.tint[1] = 0.64f; upc.tint[2] = 0.68f;
            }
            upc.tint[3] = 1.0f;
            vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(SimUnlitPush), &upc);
            draw_mesh_cmd(cmd, &app->beacon_mesh);
        }
    }

    for (int i = 0; i < beacon_count; ++i) {
        Mat4f mvp = mat4f_mul(vp_macro, mat4f_mul(
            mat4f_translate(beacon_pos[i].x, beacon_pos[i].y, beacon_pos[i].z),
            mat4f_scale(beacon_rad[i], beacon_rad[i], beacon_rad[i])));
        SimUnlitPush upc = {0};
        memcpy(upc.mvp, mvp.m, sizeof(upc.mvp));
        upc.tint[0] = 1.0f; upc.tint[1] = 1.0f; upc.tint[2] = 1.0f; upc.tint[3] = 1.0f;
        vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(SimUnlitPush), &upc);
        draw_mesh_cmd(cmd, &app->beacon_mesh);
    }

    /* ========================================================================
     * LAYER 2: LOCAL 1:1 METER SCALE (VAB Hangar OR Spaceport + PBR Rocket)
     * ======================================================================== */
    Mat4f vp_local = mat4f_identity();
    if (in_vab) {
        Mat4f proj_vab = mat4f_perspective_vk((float)(fov_y_deg * SIM_DEG2RAD), aspect, 0.25f, 900.0f);
        vp_local = mat4f_mul(proj_vab, view_mat);

        /* 1. Draw 3D PBR Vehicle Assembly Building (VAB/SPH) Hangar Interior (140m x 140m x 142m)! */
        {
            Mat4f h_model = mat4f_translate((float)-cam_pos_m.x, (float)-cam_pos_m.y, (float)-cam_pos_m.z);
            Mat4f h_mvp   = mat4f_mul(vp_local, h_model);
            SimCraftPush hpc = {0};
            memcpy(hpc.mvp, h_mvp.m, sizeof(hpc.mvp));
            hpc.light_dir[0] = (float)vab_studio_key.x; hpc.light_dir[1] = (float)vab_studio_key.y; hpc.light_dir[2] = (float)vab_studio_key.z;
            hpc.cam_pos[0]   = (float)cam_pos_m.x; hpc.cam_pos[1] = (float)cam_pos_m.y; hpc.cam_pos[2] = (float)cam_pos_m.z;
            hpc.cam_pos[3]   = 1.0f; /* Pad/Hangar architectural material mode (uses lightMVP[1]) */
            hpc.up_dir[0]    = 0.0f; hpc.up_dir[1] = 1.0f; hpc.up_dir[2] = 0.0f;
            hpc.up_dir[3]    = 0.68f; /* Soft studio fill + silky PCSS penumbra */
            hpc.fx_params[0] = (float)vstate->real_time_s;
            hpc.fx_params[1] = run_vab_shadows ? 1.0f : 0.0f;
            hpc.fx_params[2] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
            hpc.fx_params[3] = 0.0018f;
            craft_vk_draw_hangar(&app->craft, cmd, frame, &hpc);
        }

        /* 2. Draw Hangar Floor Grid, 3D Height Ruler, Selected Gizmo & CoM/CoL/CoT vectors */
        if (vab_overlay_cnt > 0) {
            Mat4f g_mvp = mat4f_mul(vp_local, mat4f_translate((float)-cam_pos_m.x, (float)-cam_pos_m.y, (float)-cam_pos_m.z));
            SimUnlitPush upc = {0};
            memcpy(upc.mvp, g_mvp.m, sizeof(upc.mvp));
            upc.tint[0] = 1.0f; upc.tint[1] = 1.0f; upc.tint[2] = 1.0f; upc.tint[3] = 1.0f;
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_unlit_lines);
            vkCmdPushConstants(cmd, app->unlit_pipe_layout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(SimUnlitPush), &upc);
            VkDeviceSize off0 = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &app->vab_overlay_vb[frame].buffer, &off0);
            vkCmdDraw(cmd, vab_overlay_cnt, 1, 0, 0);
        }

        /* Draw 3D PBR Rocket / Spaceplane inside VAB/SPH hangar */
        if (vab->part_count > 0) {
            Vec3d c_origin = (vab->mode == SIM_VAB_MODE_SPH) ? vec3d_make(0.0, 2.5, 0.0) : vec3d_make(0.0, 0.0, 0.0);
            Vec3d rel = vec3d_sub(c_origin, cam_pos_m);
            Mat4f model = mat4f_mul(mat4f_translate((float)rel.x, (float)rel.y, (float)rel.z),
                                    sim_mat4f_from_quatd(vab_preview_v.att));
            Mat4f mvp = mat4f_mul(vp_local, model);
            Quatd inv_q = sim_quatd_conj(vab_preview_v.att);
            Vec3d key_l = quatd_rotate_vec3(inv_q, vab_studio_key);
            Vec3d c_loc = quatd_rotate_vec3(inv_q, vec3d_sub(cam_pos_m, c_origin));
            Vec3d u_loc = quatd_rotate_vec3(inv_q, vec3d_make(0.0, 1.0, 0.0));

            SimCraftPush cpc = {0};
            memcpy(cpc.mvp, mvp.m, sizeof(cpc.mvp));
            cpc.light_dir[0] = (float)key_l.x; cpc.light_dir[1] = (float)key_l.y; cpc.light_dir[2] = (float)key_l.z;
            cpc.cam_pos[0]   = (float)c_loc.x; cpc.cam_pos[1]   = (float)c_loc.y; cpc.cam_pos[2]   = (float)c_loc.z;
            cpc.cam_pos[3]   = 0.0f;
            cpc.up_dir[0]    = (float)u_loc.x; cpc.up_dir[1]    = (float)u_loc.y; cpc.up_dir[2]    = (float)u_loc.z;
            cpc.up_dir[3]    = 0.64f; /* Crisp KSP studio contrast + soft self-shadowing */
            cpc.fx_params[0] = (float)vstate->real_time_s;
            cpc.fx_params[1] = run_vab_shadows ? 1.0f : 0.0f;
            cpc.fx_params[2] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
            cpc.fx_params[3] = 0.0016f;
            craft_vk_draw_vessel(&app->craft, cmd, frame, &cpc);
        }
    } else if (!in_menu && !vstate->map_view_active) {
        VkClearAttachment depth_clear = {0};
        depth_clear.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
        depth_clear.clearValue.depthStencil.depth = 1.0f;
        VkClearRect clear_rect = {0};
        clear_rect.rect.extent = app->swapchain_extent;
        clear_rect.layerCount = 1;
        vkCmdClearAttachments(cmd, 1, &depth_clear, 1, &clear_rect);

        float local_near = (ref_alt_m > 50000.0) ? 6.00f
                         : ((ref_alt_m > 25000.0) ? 3.50f
                         : ((ref_alt_m > 8000.0) ? 1.80f
                         : ((ref_alt_m > 800.0)  ? 0.75f : 0.25f)));
        float local_far = (ref_alt_m > 30000.0) ? 560000.0f : 320000.0f;
        Mat4f proj_local = mat4f_perspective_vk((float)(fov_y_deg * SIM_DEG2RAD), aspect, local_near, local_far);
        vp_local = mat4f_mul(proj_local, view_mat);
        vstate->last_vp_local = vp_local;

        Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sun_pos_m, ref_pos_m));
        float p_atm_clamped = sim_clampf((float)ref_patm, 0.0f, 1.0f);

        /* Stage 5.0.4: Draw curved local planetary terrain clipmap (0..180 km) for ALL planets & moons */
        craft_vk_draw_terrain(&app->craft, cmd, frame, sys, cam_pos_m,
                              &vp_local, sun_pos_m, (float)vstate->real_time_s);
        craft_vk_draw_scatter(&app->craft, cmd, frame, sys, cam_pos_m,
                              &vp_local, sun_pos_m, run_shadows, (float)vstate->real_time_s);

        if (pad_ground_active) {
            Vec3d pad_rel = vec3d_sub(pad_pos_m, cam_pos_m);
            Mat4f pad_model = mat4f_mul(
                mat4f_translate((float)pad_rel.x, (float)pad_rel.y, (float)pad_rel.z),
                sim_mat4f_from_quatd(pad_q));
            Mat4f pad_mvp = mat4f_mul(vp_local, pad_model);

            Quatd inv_pq = sim_quatd_conj(pad_q);
            Vec3d l_pad = quatd_rotate_vec3(inv_pq, sun_dir_w);
            Vec3d c_pad = quatd_rotate_vec3(inv_pq, vec3d_sub(cam_pos_m, pad_pos_m));
            Vec3d u_pad = quatd_rotate_vec3(inv_pq, pad_up);

            SimCraftPush cpc = {0};
            memcpy(cpc.mvp, pad_mvp.m, sizeof(cpc.mvp));
            cpc.light_dir[0] = (float)l_pad.x; cpc.light_dir[1] = (float)l_pad.y; cpc.light_dir[2] = (float)l_pad.z;
            cpc.light_dir[3] = 0.0f;
            cpc.cam_pos[0]   = (float)c_pad.x; cpc.cam_pos[1]   = (float)c_pad.y; cpc.cam_pos[2]   = (float)c_pad.z;
            cpc.cam_pos[3]   = 1.0f; /* Mode 1: pad/spaceport */
            cpc.up_dir[0]    = (float)u_pad.x; cpc.up_dir[1]    = (float)u_pad.y; cpc.up_dir[2]    = (float)u_pad.z;
            cpc.up_dir[3]    = p_atm_clamped;
            cpc.fx_params[0] = (float)vstate->real_time_s;
            cpc.fx_params[1] = run_shadows ? 1.0f : 0.0f;
            cpc.fx_params[2] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
            cpc.fx_params[3] = 0.0016f;
            craft_vk_draw_pad(&app->craft, cmd, frame, &cpc);
        }

        /* Draw charred 3D impact craters with cooling glowing embers */
        craft_vk_draw_craters(&app->craft, cmd, frame, world, cam_pos_m,
                              &vp_local, sun_pos_m, (float)vstate->real_time_s);

        /* Draw nearby vessels/debris (+ active rocket ONLY outside IVA for 60 FPS on V3D!) */
        if (in_iva && world->active_idx >= 0 && world->active_idx < (int32_t)SIM_WORLD_MAX_VESSELS) {
            world->entities[world->active_idx].active = false;
            craft_vk_draw_world_entities(&app->craft, cmd, frame, world, cam_pos_m,
                                         &vp_local, sun_pos_m, false, (float)vstate->real_time_s);
            world->entities[world->active_idx].active = true;
        } else {
            craft_vk_draw_world_entities(&app->craft, cmd, frame, world, cam_pos_m,
                                         &vp_local, sun_pos_m, run_shadows, (float)vstate->real_time_s);
        }

        if (!in_iva && vessel && vessel->current_thrust_n > 10.0) {
            Vec3d v_rel = vec3d_sub(vessel->pos_m, cam_pos_m);
            Mat4f v_model = mat4f_mul(
                mat4f_translate((float)v_rel.x, (float)v_rel.y, (float)v_rel.z),
                sim_mat4f_from_quatd(vessel->att));
            Mat4f v_mvp = mat4f_mul(vp_local, v_model);
            Vec3d c_ves = quatd_rotate_vec3(sim_quatd_conj(vessel->att), vec3d_sub(cam_pos_m, vessel->pos_m));

            float thr = (float)vessel->throttle;
            float t_now = (float)vstate->real_time_s;
            float vac_flare = 1.0f + (1.0f - p_atm_clamped) * 1.55f;
            float y_shift = (float)sim_vessel_active_bottom_y(vessel);
            bool plume_bound = false;

            /* v8.0-S9 Waterfall-Class Volumetric Plumes (throat pinned flush to bell + Prandtl-Meyer vacuum bloom!) */
            const SimWorldEntity *act_pl = sim_world_active_const(world);
            for (int pi = 0; pi < vessel->bp.part_count; ++pi) {
                const SimPartSpec *pp = &vessel->bp.parts[pi];
                bool soyuz_core_lit = (vessel->preset_idx == 10 && vessel->current_stage == 0 &&
                                       pp->stage_idx == 1 && pp->type == SIM_PART_ENGINE);
                if (pp->stage_idx != vessel->current_stage && !soyuz_core_lit) continue;
                if (pp->type != SIM_PART_ENGINE && pp->type != SIM_PART_BOOSTER) continue;
                if (pp->thrust_vac_n <= 1.0) continue;

                SimNozzlePlumePoint nozs[24];
                int n_cnt = sim_craft_collect_part_nozzles(vessel, pp, y_shift, nozs, 24);
                if (n_cnt <= 0) continue;

                if (!plume_bound) {
                    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_plume);
                    plume_bound = true;
                }
                float cluster_att = (n_cnt > 1) ? (1.0f / powf((float)n_cnt, 0.34f)) : 1.0f;

                for (int ni = 0; ni < n_cnt; ++ni) {
                    const SimNozzlePlumePoint *np = &nozs[ni];
                    bool is_srb = (np->fuel_type == 3U);
                    bool is_ion = (np->fuel_type == 4U);
                    /* Keep nozzle exit radius pinned cleanly to r_bell (expansion handled in plume.vert!) */
                    float sx = np->r_bell * (is_ion ? 0.85f : (0.78f + 0.24f * thr));
                    float sy = (0.34f + 1.18f * thr) *
                               (is_ion ? 0.62f : (is_srb ? 1.42f : (vessel->current_stage == 0 ? 1.38f : 0.96f))) *
                               (0.68f + 0.58f * fminf(np->r_bell * 1.45f, 1.9f));

                    float phase = (float)(pi * 11 + ni * 5) * 0.79f;
                    float flicker = is_ion ? 1.0f
                                           : (0.94f + 0.07f * sinf(t_now * 62.0f + phase) +
                                              0.04f * cosf(t_now * 109.0f - phase));
                    float sy_i = sy * flicker;

                    float gp_p = (act_pl && np->gimbal) ? act_pl->tvc.pitch_rad : 0.0f;
                    float gy_p = (act_pl && np->gimbal) ? act_pl->tvc.yaw_rad   : 0.0f;
                    Quatd q_gmb = quatd_mul(quatd_from_axis_angle(vec3d_make(1.0, 0.0, 0.0), (double)gp_p),
                                            quatd_from_axis_angle(vec3d_make(0.0, 0.0, 1.0), (double)gy_p));
                    Mat4f loc_m = mat4f_mul(mat4f_mul(mat4f_translate(np->x, np->y, np->z),
                                                      sim_mat4f_from_quatd(q_gmb)),
                                            mat4f_scale(sx, sy_i, sx));
                    Mat4f p_mvp = mat4f_mul(v_mvp, loc_m);

                    Vec3d c_pl = quatd_rotate_vec3(sim_quatd_conj(q_gmb),
                                                   vec3d_make(c_ves.x - (double)np->x, c_ves.y - (double)np->y, c_ves.z - (double)np->z));
                    SimPlumePush plpc = {0};
                    memcpy(plpc.mvp, p_mvp.m, sizeof(plpc.mvp));
                    plpc.cam_pos[0] = (float)(c_pl.x / fmax((double)sx, 0.05));
                    plpc.cam_pos[1] = (float)(c_pl.y / fmax((double)sy_i, 0.05));
                    plpc.cam_pos[2] = (float)(c_pl.z / fmax((double)sx, 0.05));
                    plpc.cam_pos[3] = (float)np->fuel_type;
                    plpc.plume_params[0] = t_now + phase;
                    plpc.plume_params[1] = (is_srb ? fminf(thr * 1.15f + 0.15f, 1.25f) : thr);
                    plpc.plume_params[2] = is_srb ? fmaxf(p_atm_clamped, 0.72f) : p_atm_clamped;
                    plpc.plume_params[3] = vac_flare;
                    plpc.extra[0] = 0.0f; /* Mode 0: Volumetric Rocket Engine Plume */
                    plpc.extra[1] = is_srb ? 0.85f : (vessel->current_stage == 0 ? 1.85f : 2.35f);
                    plpc.extra[2] = 0.0f;
                    plpc.extra[3] = cluster_att;

                    vkCmdPushConstants(cmd, app->plume_pipe_layout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(SimPlumePush), &plpc);
                    draw_mesh_cmd(cmd, &app->plume_mesh);
                }
            }
        }

        /* v8.0-S9: 3D Volumetric Hypersonic Reentry Plasma Bow-Shock Cocoon + Transonic Mach 1.0 Vapor Cone! */
        if (!in_iva && vessel && vessel->state == SIM_FLIGHT_FLYING &&
            vessel->surf_speed_mps > 210.0 && app->reentry_mesh.index_count > 0) {
            const SimCelestialBody *ab = &sys->bodies[vessel->soi_body];
            double a_sound = (ab->surface_type == SIM_SURF_MARS_LIKE) ? 240.0
                           : ((ab->surface_type == SIM_SURF_VENUS_CLOUD) ? 410.0
                                                                         : fmax(295.0, 340.0 - vessel->altitude_m * 0.004));
            float mach_now = (float)(vessel->surf_speed_mps / a_sound);
            float rh_now   = sim_clampf((float)vessel->reentry_heat, 0.0f, 1.0f);
            float vapor_w  = 0.0f;
            if (ab->surface_type == SIM_SURF_EARTH_LIKE && vessel->atmo_pressure_atm > 0.10 &&
                mach_now > 0.86f && mach_now < 1.18f && rh_now < 0.05f) {
                float dm = fabsf(mach_now - 1.00f);
                vapor_w = (1.0f - sim_smoothstepf(0.02f, 0.16f, dm)) * sim_clampf((float)vessel->atmo_pressure_atm * 1.4f, 0.0f, 1.0f);
            }

            if (rh_now > 0.03f || vapor_w > 0.02f) {
                Vec3d v_dir = vec3d_norm(vessel->surf_vel_mps);
                Vec3d ref_up = (fabs(v_dir.y) < 0.90) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
                Vec3d ax_x = vec3d_norm(vec3d_cross(ref_up, v_dir));
                Vec3d ax_z = vec3d_norm(vec3d_cross(v_dir, ax_x));
                Quatd q_vel = sim_quatd_from_basis(ax_x, v_dir, ax_z);

                double bot_y = sim_vessel_active_bottom_y(vessel);
                double top_y = vessel->bp.stage_top_y_m[vessel->bp.stage_count - 1];
                double act_h = fmax(top_y - bot_y, 3.0);
                float max_r  = 1.6f;
                for (int pi = 0; pi < vessel->bp.part_count; ++pi) {
                    const SimPartSpec *pp = &vessel->bp.parts[pi];
                    if (pp->stage_idx < vessel->current_stage) continue;
                    float er = fmaxf(pp->radius_m, pp->top_radius_m) + pp->radial_offset_m;
                    if (er > max_r) max_r = er;
                }

                Vec3d nose_w = quatd_rotate_vec3(vessel->att, vec3d_make(0.0, 1.0, 0.0));
                double align = vec3d_dot(nose_w, v_dir);
                double mid_y = act_h * 0.45;
                Vec3d mid_w  = vec3d_add(vessel->pos_m, vec3d_scale(nose_w, mid_y));

                bool is_vapor = (rh_now <= 0.03f);
                /* Place bow-shock apex right ahead of leading stagnation face (heatshield if retrograde, nose if prograde) */
                double lead_dist = is_vapor ? (act_h * 0.25) : (fabs(align) * (act_h * 0.48) + (1.0 - fabs(align)) * (double)max_r + 0.55);
                Vec3d apex_w = vec3d_add(mid_w, vec3d_scale(v_dir, lead_dist));
                Vec3d rel_ap = vec3d_sub(apex_w, cam_pos_m);

                float rad_sc = max_r * (is_vapor ? 1.15f : (1.18f + 0.28f * rh_now));
                float len_sc = is_vapor ? fmaxf(max_r * 1.4f, 2.2f)
                                        : fmaxf((float)act_h * 0.36f, max_r * 1.85f) * (0.75f + 0.45f * rh_now);

                Mat4f sh_mod = mat4f_mul(mat4f_mul(mat4f_translate((float)rel_ap.x, (float)rel_ap.y, (float)rel_ap.z),
                                                   sim_mat4f_from_quatd(q_vel)),
                                         mat4f_scale(rad_sc, len_sc, rad_sc));
                Mat4f sh_mvp = mat4f_mul(vp_local, sh_mod);
                Vec3d c_sh   = quatd_rotate_vec3(sim_quatd_conj(q_vel), vec3d_sub(cam_pos_m, apex_w));

                float atmo_chem = (ab->surface_type == SIM_SURF_MARS_LIKE) ? 1.0f
                                : ((ab->surface_type == SIM_SURF_VENUS_CLOUD) ? 2.0f
                                : ((ab->surface_type == SIM_SURF_GAS_JUPITER || ab->surface_type == SIM_SURF_GAS_SATURN ||
                                    ab->surface_type == SIM_SURF_ICE_URANUS || ab->surface_type == SIM_SURF_ICE_NEPTUNE) ? 3.0f : 0.0f));

                SimPlumePush spc = {0};
                memcpy(spc.mvp, sh_mvp.m, sizeof(spc.mvp));
                spc.cam_pos[0] = (float)(c_sh.x / fmax((double)rad_sc, 0.1));
                spc.cam_pos[1] = (float)(c_sh.y / fmax((double)len_sc, 0.1));
                spc.cam_pos[2] = (float)(c_sh.z / fmax((double)rad_sc, 0.1));
                spc.cam_pos[3] = atmo_chem;
                spc.plume_params[0] = (float)vstate->real_time_s;
                spc.plume_params[1] = is_vapor ? vapor_w : rh_now;
                spc.plume_params[2] = p_atm_clamped;
                spc.plume_params[3] = sim_clampf((mach_now - 3.0f) / 18.0f, 0.0f, 1.0f);
                spc.extra[0] = is_vapor ? 2.0f : 1.0f;
                spc.extra[1] = 1.0f;
                spc.extra[2] = mach_now;
                spc.extra[3] = is_vapor ? 0.85f : 1.15f;

                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_plume);
                vkCmdPushConstants(cmd, app->plume_pipe_layout,
                                   VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                   0, sizeof(SimPlumePush), &spc);
                draw_mesh_cmd(cmd, &app->reentry_mesh);
            }
        }

        /* Two-pass 3D particles: thick dark explosion smoke + fireball/sparks/pyro/RCS */
        craft_vk_draw_particles(&app->craft, cmd, frame, &vp_local);

        /* Layer 2B: 3D Interactive Cockpit Interior (IVA) drawn cleanly in front of exterior viewport */
        if (in_iva) {
            vkCmdClearAttachments(cmd, 1, &depth_clear, 1, &clear_rect);
            craft_vk_draw_iva(&app->craft, cmd, frame, iva, world, sun_pos_m, &iva_vp_mat,
                              app->pipeline_unlit_solid, app->pipeline_unlit_lines,
                              app->unlit_pipe_layout, (float)vstate->real_time_s);
        }
    }

    /* ========================================================================
     * LAYER 3: OPTICAL BLOOM + TRUE 3D GPU NAVBALL + SINGLE-BATCH SDF HUD
     * ======================================================================== */
    if (vstate->enable_bloom && !in_vab) {
        sim_hud_vk_draw_scene_bloom(&app->hud, cmd, sys, in_menu ? NULL : world, in_menu ? NULL : vessel, cam_pos_m,
                                    &vp_macro, (in_menu || vstate->map_view_active) ? NULL : &vp_local,
                                    aspect, (in_menu || vstate->map_view_active),
                                    pad_ground_active, pad_pos_m, pad_q, (float)vstate->real_time_s);
        if (!in_menu && !vstate->map_view_active) {
            Vec3d fl_pos;
            float fl_int = 0.0f, fl_rad = 0.0f;
            if (craft_vk_find_explosion_flash(world, cam_pos_m, &fl_pos, &fl_int, &fl_rad)) {
                sim_hud_vk_draw_explosion_bloom(&app->hud, cmd, cam_pos_m, &vp_local, aspect,
                                                fl_pos, fl_int, fl_rad, (float)vstate->real_time_s);
            }
        }
    }
    /* End Linear 16-bit HDR 3D Scene Pass (hdr_image[frame] transitions -> SHADER_READ_ONLY_OPTIMAL) */
    vkCmdEndRenderPass(cmd);

    /* ========================================================================
     * LAYER 3B: MULTI-PASS DUAL-KAWASE HDR BLOOM (1/4 Karis -> 1/8 Down -> 1/4 Up)
     * Skipped completely when Bloom is OFF (after 1st-frame layout init) for max V3D/Mobile FPS!
     * ======================================================================== */
    if (vstate->enable_bloom || !app->bloom_ready[frame]) {
        app->bloom_ready[frame] = true;
        VkRenderPassBeginInfo brp = {0};
        brp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        brp.renderPass = app->bloom_render_pass;

        VkViewport bvp = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f };
        VkRect2D   bsc = { {0, 0}, {0, 0} };
        SimPostBloomPush bpc;

        /* Pass 3: Karis-Weighted Bright Extract (Full HDR -> Bloom A 1/4 res) */
        brp.framebuffer = app->bloom_a_fb[frame];
        brp.renderArea.extent = app->bloom_a_extent;
        vkCmdBeginRenderPass(cmd, &brp, VK_SUBPASS_CONTENTS_INLINE);
        bvp.width = (float)app->bloom_a_extent.width; bvp.height = (float)app->bloom_a_extent.height;
        bsc.extent = app->bloom_a_extent;
        vkCmdSetViewport(cmd, 0, 1, &bvp);
        vkCmdSetScissor(cmd, 0, 1, &bsc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_post_bloom);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->post_bloom_pipe_layout,
                                0, 1, &app->post_extract_ds[frame], 0, NULL);
        bpc.params[0] = 1.0f / (float)app->swapchain_extent.width;
        bpc.params[1] = 1.0f / (float)app->swapchain_extent.height;
        bpc.params[2] = 0.0f; /* Mode 0: Karis Bright Extract */
        bpc.params[3] = in_vab ? 1.45f : 1.05f;
        vkCmdPushConstants(cmd, app->post_bloom_pipe_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(bpc), &bpc);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);

        /* Pass 4: Dual-Kawase Downsample (Bloom A 1/4 -> Bloom B 1/8 res) */
        brp.framebuffer = app->bloom_b_fb[frame];
        brp.renderArea.extent = app->bloom_b_extent;
        vkCmdBeginRenderPass(cmd, &brp, VK_SUBPASS_CONTENTS_INLINE);
        bvp.width = (float)app->bloom_b_extent.width; bvp.height = (float)app->bloom_b_extent.height;
        bsc.extent = app->bloom_b_extent;
        vkCmdSetViewport(cmd, 0, 1, &bvp);
        vkCmdSetScissor(cmd, 0, 1, &bsc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_post_bloom);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->post_bloom_pipe_layout,
                                0, 1, &app->post_down_ds[frame], 0, NULL);
        bpc.params[0] = 1.0f / (float)app->bloom_a_extent.width;
        bpc.params[1] = 1.0f / (float)app->bloom_a_extent.height;
        bpc.params[2] = 1.0f; /* Mode 1: Dual-Kawase Down */
        bpc.params[3] = 1.15f;
        vkCmdPushConstants(cmd, app->post_bloom_pipe_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(bpc), &bpc);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);

        /* Pass 5: Dual-Kawase Smooth Upsample (Bloom B 1/8 -> Bloom A 1/4 res) */
        brp.framebuffer = app->bloom_a_fb[frame];
        brp.renderArea.extent = app->bloom_a_extent;
        vkCmdBeginRenderPass(cmd, &brp, VK_SUBPASS_CONTENTS_INLINE);
        bvp.width = (float)app->bloom_a_extent.width; bvp.height = (float)app->bloom_a_extent.height;
        bsc.extent = app->bloom_a_extent;
        vkCmdSetViewport(cmd, 0, 1, &bvp);
        vkCmdSetScissor(cmd, 0, 1, &bsc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_post_bloom);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->post_bloom_pipe_layout,
                                0, 1, &app->post_up_ds[frame], 0, NULL);
        bpc.params[0] = 1.0f / (float)app->bloom_b_extent.width;
        bpc.params[1] = 1.0f / (float)app->bloom_b_extent.height;
        bpc.params[2] = 2.0f; /* Mode 2: Dual-Kawase Up */
        bpc.params[3] = 1.25f;
        vkCmdPushConstants(cmd, app->post_bloom_pipe_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(bpc), &bpc);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        vkCmdEndRenderPass(cmd);
    }

    /* ========================================================================
     * LAYER 4: FINAL SWAPCHAIN AgX FILMIC COMPOSITE + CRISP 2D/3D HUD OVERLAY
     * ======================================================================== */
    {
        /* Smooth Auto-Exposure (Eye Adaptation) based on sun glare, reentry plasma & hangar lighting */
        float tgt_exp = in_vab ? 1.10f : (vstate->map_view_active ? 1.06f : 1.02f);
        if (!in_vab && !vstate->map_view_active) {
            Vec3d cam_fwd_w = vec3d_make(-(double)view_mat.m[2], -(double)view_mat.m[6], -(double)view_mat.m[10]);
            Vec3d to_sun_w  = vec3d_norm(vec3d_sub(sun_pos_m, cam_pos_m));
            double sun_dot  = vec3d_dot(cam_fwd_w, to_sun_w);
            if (sun_dot > 0.78) {
                tgt_exp -= (float)((sun_dot - 0.78) / 0.22) * 0.16f;
            }
            if (vessel && vessel->reentry_heat > 0.15) {
                tgt_exp -= (float)vessel->reentry_heat * 0.14f;
            }
            if (vessel && vessel->current_thrust_n > 10.0 && vessel->altitude_m < 600.0) {
                tgt_exp -= 0.06f * (float)vessel->throttle;
            }
        }
        if (vstate->cur_exposure < 0.2f) vstate->cur_exposure = tgt_exp;
        vstate->cur_exposure += (tgt_exp - vstate->cur_exposure) * 0.06f;

        VkRenderPassBeginInfo frp = {0};
        frp.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        frp.renderPass = app->render_pass;
        frp.framebuffer = app->framebuffers[img_idx];
        frp.renderArea.extent = app->swapchain_extent;
        vkCmdBeginRenderPass(cmd, &frp, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        bool is_srgb_sc = (app->swapchain_format == VK_FORMAT_B8G8R8A8_SRGB ||
                           app->swapchain_format == VK_FORMAT_R8G8B8A8_SRGB);
        SimPostCompPush cpc = {0};
        cpc.params[0] = vstate->cur_exposure;
        cpc.params[1] = vstate->enable_bloom ? (in_vab ? 0.10f : 0.26f) : 0.0f;
        cpc.params[2] = (in_menu || in_vab || vstate->map_view_active) ? 0.04f : 0.13f;
        cpc.params[3] = is_srgb_sc ? 1.0f : 0.0f;
        cpc.extra[0]  = (float)vstate->real_time_s;
        float chroma_amt = 0.0f;
        if (!in_menu && !in_vab && !vstate->map_view_active) {
            chroma_amt = in_iva ? 0.10f : 0.14f;
            if (vessel && vessel->reentry_heat > 0.05) {
                chroma_amt += (float)vessel->reentry_heat * 0.42f;
            }
            if (vessel && vessel->cam_shake > 0.05) {
                chroma_amt += (float)vessel->cam_shake * 0.24f;
            }
            if (chroma_amt > 0.65f) chroma_amt = 0.65f;
        }
        cpc.extra[1]  = 1.08f; /* Rich filmic color saturation */
        cpc.extra[2]  = 1.04f; /* Crisp micro-contrast */
        cpc.extra[3]  = chroma_amt;

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->pipeline_post_comp);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, app->post_comp_pipe_layout,
                                0, 1, &app->post_comp_ds[frame], 0, NULL);
        vkCmdPushConstants(cmd, app->post_comp_pipe_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(cpc), &cpc);
        vkCmdDraw(cmd, 3, 1, 0, 0);

        if (draw_hud_now) {
            sim_hud_vk_render(&app->hud, cmd, frame, (in_menu || in_vab || (replay && replay->crash.active)) ? NULL : vessel, sys,
                              (float)app->swapchain_extent.width,
                              (float)app->swapchain_extent.height);
        }
        vkCmdEndRenderPass(cmd);
    }
    VK_CHECK(vkEndCommandBuffer(cmd));

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo si = {0};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.waitSemaphoreCount = 1;
    si.pWaitSemaphores = &app->image_available[frame];
    si.pWaitDstStageMask = &wait_stage;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    si.signalSemaphoreCount = 1;
    si.pSignalSemaphores = &app->render_finished[img_idx];
    VK_CHECK(vkQueueSubmit(app->graphics_queue, 1, &si, app->in_flight[frame]));

    VkPresentInfoKHR pi = {0};
    pi.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    pi.waitSemaphoreCount = 1;
    pi.pWaitSemaphores = &app->render_finished[img_idx];
    pi.swapchainCount = 1;
    pi.pSwapchains = &app->swapchain;
    pi.pImageIndices = &img_idx;

    VkResult pres = vkQueuePresentKHR(app->present_queue, &pi);
    if (pres == VK_ERROR_SURFACE_LOST_KHR) {
        if (!recreate_surface_and_swapchain(app)) return false;
    } else
#ifdef __ANDROID__
    if (pres == VK_ERROR_OUT_OF_DATE_KHR || app->framebuffer_resized) {
        app->framebuffer_resized = false;
        if (!recreate_swapchain(app)) return false;
    } else if (pres != VK_SUCCESS && pres != VK_SUBOPTIMAL_KHR) {
#else
    if (pres == VK_ERROR_OUT_OF_DATE_KHR || pres == VK_SUBOPTIMAL_KHR || app->framebuffer_resized) {
        app->framebuffer_resized = false;
        if (!recreate_swapchain(app)) return false;
    } else if (pres != VK_SUCCESS) {
#endif
        fprintf(stderr, "[Vulkan ERROR] vkQueuePresentKHR failed (%d)\n", (int)pres);
        return false;
    }

    app->current_frame = (app->current_frame + 1) % MAX_FRAMES_IN_FLIGHT;
    return true;
}

static void vk_app_shutdown(VkApp *app) {
    if (app->device) {
        vkDeviceWaitIdle(app->device);
        for (int l = 0; l < 3; ++l) destroy_gpu_mesh(app, &app->planet_lod[l]);
        for (int l = 0; l < 2; ++l) destroy_gpu_mesh(app, &app->atmo_lod[l]);
        craft_vk_shutdown(&app->craft);
        sim_hud_vk_shutdown(&app->hud);
        destroy_gpu_mesh(app, &app->plume_mesh);
        destroy_gpu_mesh(app, &app->reentry_mesh);
        for (int i = 0; i < SIM_BODY_COUNT; ++i) {
            destroy_gpu_mesh(app, &app->orbit_meshes[i]);
            destroy_gpu_texture(app, &app->body_albedo[i]);
            destroy_gpu_texture(app, &app->body_detail[i]);
        }
        destroy_gpu_texture(app, &app->detail_rock_tex);
        destroy_gpu_texture(app, &app->detail_earth_tex);
        destroy_gpu_mesh(app, &app->saturn_rings_mesh);
        destroy_gpu_mesh(app, &app->beacon_mesh);

        for (uint32_t i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i) {
            destroy_gpu_buffer(app, &app->traj_vb[i]);
            destroy_gpu_buffer(app, &app->preview_vb[i]);
            destroy_gpu_buffer(app, &app->vab_overlay_vb[i]);
            if (app->image_available[i]) vkDestroySemaphore(app->device, app->image_available[i], NULL);
            if (app->in_flight[i]) vkDestroyFence(app->device, app->in_flight[i], NULL);
        }

        if (app->planet_sampler) vkDestroySampler(app->device, app->planet_sampler, NULL);
        if (app->detail_sampler) vkDestroySampler(app->device, app->detail_sampler, NULL);
        if (app->planet_desc_pool) vkDestroyDescriptorPool(app->device, app->planet_desc_pool, NULL);
        if (app->planet_desc_layout) vkDestroyDescriptorSetLayout(app->device, app->planet_desc_layout, NULL);
        if (app->cmd_pool) vkDestroyCommandPool(app->device, app->cmd_pool, NULL);

        if (app->pipeline_sky) vkDestroyPipeline(app->device, app->pipeline_sky, NULL);
        if (app->pipeline_planet) vkDestroyPipeline(app->device, app->pipeline_planet, NULL);
        if (app->pipeline_clouds) vkDestroyPipeline(app->device, app->pipeline_clouds, NULL);
        if (app->pipeline_clouds_inner) vkDestroyPipeline(app->device, app->pipeline_clouds_inner, NULL);
        if (app->pipeline_atmo) vkDestroyPipeline(app->device, app->pipeline_atmo, NULL);
        if (app->pipeline_unlit_solid) vkDestroyPipeline(app->device, app->pipeline_unlit_solid, NULL);
        if (app->pipeline_unlit_lines) vkDestroyPipeline(app->device, app->pipeline_unlit_lines, NULL);
        if (app->pipeline_plume) vkDestroyPipeline(app->device, app->pipeline_plume, NULL);

        if (app->sky_pipe_layout) vkDestroyPipelineLayout(app->device, app->sky_pipe_layout, NULL);
        if (app->planet_pipe_layout) vkDestroyPipelineLayout(app->device, app->planet_pipe_layout, NULL);
        if (app->atmo_pipe_layout) vkDestroyPipelineLayout(app->device, app->atmo_pipe_layout, NULL);
        if (app->unlit_pipe_layout) vkDestroyPipelineLayout(app->device, app->unlit_pipe_layout, NULL);
        if (app->plume_pipe_layout) vkDestroyPipelineLayout(app->device, app->plume_pipe_layout, NULL);

        cleanup_swapchain(app);
        if (app->pipeline_post_bloom) vkDestroyPipeline(app->device, app->pipeline_post_bloom, NULL);
        if (app->pipeline_post_comp)  vkDestroyPipeline(app->device, app->pipeline_post_comp, NULL);
        if (app->post_bloom_pipe_layout) vkDestroyPipelineLayout(app->device, app->post_bloom_pipe_layout, NULL);
        if (app->post_comp_pipe_layout)  vkDestroyPipelineLayout(app->device, app->post_comp_pipe_layout, NULL);
        if (app->post_desc_pool) vkDestroyDescriptorPool(app->device, app->post_desc_pool, NULL);
        if (app->post_bloom_desc_layout) vkDestroyDescriptorSetLayout(app->device, app->post_bloom_desc_layout, NULL);
        if (app->post_comp_desc_layout)  vkDestroyDescriptorSetLayout(app->device, app->post_comp_desc_layout, NULL);
        if (app->post_sampler) vkDestroySampler(app->device, app->post_sampler, NULL);
        if (app->hdr_render_pass)   vkDestroyRenderPass(app->device, app->hdr_render_pass, NULL);
        if (app->bloom_render_pass) vkDestroyRenderPass(app->device, app->bloom_render_pass, NULL);
        if (app->render_pass)       vkDestroyRenderPass(app->device, app->render_pass, NULL);
        vkDestroyDevice(app->device, NULL);
    }
    if (app->surface) vkDestroySurfaceKHR(app->instance, app->surface, NULL);
    if (app->instance) vkDestroyInstance(app->instance, NULL);
    if (app->window) SDL_DestroyWindow(app->window);
    if (app->render_mutex) {
        SDL_DestroyMutex(app->render_mutex);
        app->render_mutex = NULL;
    }
    SDL_Quit();
    sim_jobs_shutdown(&app->jobs);
}

static char sdl_key_to_gnc_char(SDL_Keycode key) {
    if (key >= SDLK_0 && key <= SDLK_9) return (char)('0' + (key - SDLK_0));
    if (key == SDLK_PERIOD)    return '.';
    if (key == SDLK_MINUS)     return '-';
    if (key == SDLK_BACKSPACE) return '\b';
    if (key == SDLK_RETURN)    return '\r';
    if (key == SDLK_ESCAPE)    return 27;
    return 0;
}

static char sdl_key_to_text_char(SDL_Keycode key, bool shift) {
    if (key >= 'a' && key <= 'z') return shift ? (char)(key - 'a' + 'A') : (char)key;
    if (key >= SDLK_0 && key <= SDLK_9) return (char)('0' + (key - SDLK_0));
    if (key == SDLK_MINUS)     return shift ? '_' : '-';
    if (key == SDLK_SPACE)     return ' ';
    if (key == SDLK_TAB)       return '\t';
    if (key == SDLK_BACKSPACE) return '\b';
    if (key == SDLK_RETURN)    return '\r';
    if (key == SDLK_ESCAPE)    return 27;
    return 0;
}


#ifdef __ANDROID__
typedef struct {
    VkApp *app;
    SimAudioSystem *audio;
    SimTouchState *touch;
    SimWorld *world;
    SimMenuState *menu;
} AndroidLifecycleCtx;

/* Runs synchronously on Android's UI thread BEFORE ANativeWindow is destroyed!
 * Locking render_mutex guarantees draw_frame() finishes cleanly before we release
 * VkSwapchainKHR + VkSurfaceKHR — eliminating background/reopen Vulkan crashes! */
static int SDLCALL android_lifecycle_filter(void *userdata, SDL_Event *event) {
    AndroidLifecycleCtx *lc = (AndroidLifecycleCtx *)userdata;
    if (!lc || !lc->app || !event) return 1;
    VkApp *app = lc->app;

    if (event->type == SDL_APP_WILLENTERBACKGROUND) {
        if (app->render_mutex) SDL_LockMutex(app->render_mutex);
        app->surface_paused = true;
        if (lc->touch) sim_touch_reset_holds(lc->touch);
        if (lc->audio && lc->audio->device_open && lc->audio->sdl_dev_id != 0) {
            SDL_PauseAudioDevice((SDL_AudioDeviceID)lc->audio->sdl_dev_id, 1);
        }
        if (lc->world) sim_world_save(lc->world, "worlds");
        if (lc->menu)  sim_settings_save(&lc->menu->settings, lc->menu->settings_path);
        if (app->device) {
            vkDeviceWaitIdle(app->device);
            cleanup_swapchain(app);
        }
        if (app->instance && app->surface) {
            vkDestroySurfaceKHR(app->instance, app->surface, NULL);
            app->surface = VK_NULL_HANDLE;
        }
        app->need_surface_rebuild = true;
        if (app->render_mutex) SDL_UnlockMutex(app->render_mutex);
        return 0;
    } else if (event->type == SDL_APP_DIDENTERFOREGROUND) {
        if (app->render_mutex) SDL_LockMutex(app->render_mutex);
        app->need_surface_rebuild = true;
        app->framebuffer_resized = true;
        app->surface_paused = false;
        if (lc->audio && lc->audio->device_open && lc->audio->sdl_dev_id != 0) {
            SDL_PauseAudioDevice((SDL_AudioDeviceID)lc->audio->sdl_dev_id, 0);
        }
        if (app->render_mutex) SDL_UnlockMutex(app->render_mutex);
        return 0;
    } else if (event->type == SDL_APP_TERMINATING) {
        if (app->render_mutex) SDL_LockMutex(app->render_mutex);
        app->app_terminating = true;
        app->surface_paused = true;
        if (lc->world) sim_world_save(lc->world, "worlds");
        if (lc->menu)  sim_settings_save(&lc->menu->settings, lc->menu->settings_path);
        if (app->render_mutex) SDL_UnlockMutex(app->render_mutex);
        return 1;
    }
    return 1;
}
#endif

int main(int argc, char **argv) {
    bool mobile_mode = false;
#ifdef __ANDROID__
    mobile_mode = true;
    android_prepare_storage_and_assets();
#endif
    for (int i = 1; i < argc; ++i) {
        if (argv[i] && strcmp(argv[i], "--mobile") == 0) mobile_mode = true;
    }

    static const char *WORLD_SLOTS[3] = { "Mission_1", "Mission_2", "Mission_3" };

    SimWorld        *world  = (SimWorld *)calloc(1, sizeof(SimWorld));
    SimModManager   *mods   = (SimModManager *)calloc(1, sizeof(SimModManager));
    SimVabState     *vab    = (SimVabState *)calloc(1, sizeof(SimVabState));
    SimAudioSystem  *audio  = (SimAudioSystem *)calloc(1, sizeof(SimAudioSystem));
    SimReplaySystem *replay = (SimReplaySystem *)calloc(1, sizeof(SimReplaySystem));
    SimMenuState    *menu   = (SimMenuState *)calloc(1, sizeof(SimMenuState));
    SimIvaState     *iva    = (SimIvaState *)calloc(1, sizeof(SimIvaState));
    if (!world || !mods || !vab || !audio || !replay || !menu || !iva || !sim_iva_init(iva)) {
        fprintf(stderr, "[ERROR] Out of memory allocating Stage 6 subsystems\n");
        sim_iva_shutdown(iva);
        free(iva); free(menu); free(replay); free(audio); free(vab); free(mods); free(world);
        return 1;
    }
    sim_iva_reset_look(iva);

    sim_mods_init(mods, "mods", "texturepacks", "crafts");
    sim_audio_init(audio, "assets/sounds", mods);
    sim_menu_init(menu, "worlds", SIM_MENU_SETTINGS_PATH, mods, audio);
    sim_vab_init(vab, mods);
    sim_replay_init(replay);

    if (!sim_world_load(world, "worlds", menu->settings.last_world_name)) {
        sim_world_init(world, menu->settings.last_world_name, 0);
    }
    sim_mods_apply_solar_overrides(mods, &world->solar);

    SimWorldEntity *init_ent = sim_world_active(world);
    SimVessel *init_vessel = init_ent ? &init_ent->vessel : NULL;

    VkApp app;
    memset(&app, 0, sizeof(app));
    if (!vk_app_init(&app, &world->solar, init_vessel, mods,
                     menu->settings.window_w, menu->settings.window_h, menu->settings.fullscreen)) {
        sim_audio_shutdown(audio);
        vk_app_shutdown(&app);
        sim_iva_shutdown(iva);
        free(iva); free(menu); free(replay); free(audio); free(vab); free(mods); free(world);
        return 1;
    }

    SimCamera map_cam;
    sim_camera_init(&map_cam);

    SimInteractState interact;
    sim_interact_init(&interact);

    SimGncState gnc;
    sim_gnc_init(&gnc);

    SimViewState vstate;
    memset(&vstate, 0, sizeof(vstate));
    vstate.focus_body = SIM_BODY_EARTH;
    vstate.pad_body = SIM_BODY_EARTH;
    vstate.last_soi_body = SIM_BODY_EARTH;
    vstate.show_orbits = true;
    vstate.show_beacons = true;
    vstate.show_atmosphere = true;
    vstate.show_clouds_lights = true;
    vstate.enable_bump = true;
    vstate.enable_detail = true;
    vstate.enable_shadows = (menu->settings.shadow_quality > 0);
    vstate.enable_bloom = menu->settings.bloom_enabled;
    vstate.show_hud = true;
    vstate.show_help = !mobile_mode;
    vstate.mobile_layout = mobile_mode;
    vstate.fps = 60.0;
    vstate.cur_exposure = 1.02f;

    SimTouchState touch;
    sim_touch_init(&touch, mobile_mode);
#ifdef __ANDROID__
    AndroidLifecycleCtx lc_ctx = { &app, audio, &touch, world, menu };
    SDL_SetEventFilter(android_lifecycle_filter, &lc_ctx);
#endif
    vstate.last_fov_rad = map_cam.fov_y_deg * SIM_DEG2RAD;
    vstate.last_render_scale = 1.0;

    focus_map_on_body(&map_cam, &world->solar, &vstate, SIM_BODY_EARTH, true);

    bool running = true;
    bool app_paused = false;
    bool dragging = false;
    bool iva_look_drag = false;
    SimScrollDrag sb_drag = { SB_TGT_NONE, false, 0 };
    bool fullscreen = menu->settings.fullscreen;
    int mouse_x = 640, mouse_y = 360;
    uint32_t seen_stage_ev = world->stage_event_count;
    uint32_t seen_chute_ev = world->chute_event_count;
    uint32_t seen_expl_ev  = world->explosion_event_count;

    uint64_t freq = SDL_GetPerformanceFrequency();
    uint64_t last_tick = SDL_GetPerformanceCounter();
    double fps_timer = 0.0;
    uint32_t fps_frames = 0;

    while (running) {
        uint64_t now = SDL_GetPerformanceCounter();
        double dt = (double)(now - last_tick) / (double)freq;
        if (dt > 0.05) dt = 0.05;
        last_tick = now;
        vstate.real_time_s += dt;

        SimWorldEntity *act = sim_world_active(world);

        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT || e.type == SDL_APP_TERMINATING) {
                running = false;
            } else if (e.type == SDL_APP_WILLENTERBACKGROUND) {
                app_paused = true;
                sb_drag.active = SB_TGT_NONE;
                sim_touch_reset_holds(&touch);
                if (app.device) vkDeviceWaitIdle(app.device);
            } else if (e.type == SDL_APP_DIDENTERFOREGROUND) {
                app_paused = false;
                app.framebuffer_resized = true;
                last_tick = SDL_GetPerformanceCounter();
            } else if (e.type == SDL_FINGERDOWN && touch.enabled) {
                float ww = (float)app.swapchain_extent.width;
                float wh = (float)app.swapchain_extent.height;
                float fx = e.tfinger.x * ww;
                float fy = e.tfinger.y * wh;
                bool t_menu = sim_menu_is_open(menu);
                bool t_vab  = (!t_menu && vab->open);
                bool t_crash = replay->crash.active;
                bool t_flight = (!t_menu && !t_vab && !t_crash);
                bool t_iva = (t_flight && !vstate.map_view_active && interact.cam.mode == SIM_CAM_IVA);
                SimScrollTarget hit_sb = ui_hit_any_scrollbar(fx, fy, 10.0f, ww, wh, vstate.mobile_layout,
                                                              t_menu, t_vab, t_crash, vstate.map_view_active, t_iva);
                if (hit_sb != SB_TGT_NONE) {
                    sb_drag.active = hit_sb;
                    sb_drag.by_touch = true;
                    sb_drag.finger_id = (int64_t)e.tfinger.fingerId;
                    dragging = false;
                    interact.lmb_down = false;
                    sim_touch_claim_ui_finger(&touch, sb_drag.finger_id, fx, fy);
                    ui_apply_scrollbar_value(hit_sb, fy, true, ww, wh, vstate.mobile_layout,
                                             vab, mods, &interact, world, &map_cam, iva,
                                             t_menu, t_vab, t_crash, vstate.map_view_active, t_iva);
                    continue;
                }
                SimTouchAction ta = SIM_TOUCH_ACT_NONE;
                if (sim_touch_handle_finger_down(&touch, (int64_t)e.tfinger.fingerId, fx, fy,
                                                 ww, wh, t_flight, vstate.map_view_active, t_iva, &ta)) {
                    dragging = false;
                    if (ta != SIM_TOUCH_ACT_NONE) {
                        sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.85f, 1.0f);
                    }
                    switch (ta) {
                    case SIM_TOUCH_ACT_STAGE:
                        if (act && act->vessel.is_rover) {
                            touch.rover_brake_toggle = !touch.rover_brake_toggle;
                            if (touch.rover_brake_toggle) touch.rover_turbo_toggle = false;
                        } else if (act && act->vessel.state == SIM_FLIGHT_FLYING &&
                            act->vessel.stage_ignited &&
                            act->vessel.current_stage + 1 >= act->vessel.bp.stage_count &&
                            act->vessel.altitude_m < 25000.0 &&
                            sim_vessel_has_chute(&act->vessel) &&
                            (act->vessel.chute_state == SIM_CHUTE_STOWED ||
                             act->vessel.chute_state == SIM_CHUTE_REEFED)) {
                            sim_world_deploy_chute_active(world);
                        } else {
                            sim_world_stage_active(world);
                        }
                        break;
                    case SIM_TOUCH_ACT_CAM_CYCLE:
                        if (!vstate.map_view_active) {
                            SimFlightCamMode nm = sim_interact_cycle_camera(&interact, world, vstate.last_cam_pos_m);
                            if (nm == SIM_CAM_IVA) {
                                sim_iva_reset_look(iva);
                                if (gnc.open) sim_gnc_toggle(&gnc);
                            }
                        }
                        break;
                    case SIM_TOUCH_ACT_MAP_TOGGLE:
                        vstate.map_view_active = !vstate.map_view_active;
                        sim_interact_close_menu(&interact);
                        if (vstate.map_view_active && act) {
                            focus_map_on_body(&map_cam, &world->solar, &vstate, act->vessel.soi_body, true);
                        }
                        break;
                    case SIM_TOUCH_ACT_GNC_TOGGLE: sim_gnc_toggle(&gnc); break;
                    case SIM_TOUCH_ACT_SAS_TOGGLE:   if (act) act->vessel.sas_damp = !act->vessel.sas_damp; break;
                    case SIM_TOUCH_ACT_RCS_TOGGLE:   if (act) act->rcs.enabled = !act->rcs.enabled; break;
                    case SIM_TOUCH_ACT_LEGS_TOGGLE:
                        if (act && (act->vessel.is_rover || act->vessel.is_station)) {
                            sim_world_cycle_active(world, 1, false);
                            sim_interact_close_menu(&interact);
                            touch.rover_brake_toggle = false;
                            touch.rover_turbo_toggle = false;
                            act = sim_world_active(world);
                            if (act) interact.cam.orbit_dist_m = act->vessel.is_rover ? 9.5 : (act->vessel.is_station ? 46.0 : 32.0);
                        } else if (act) {
                            sim_vessel_toggle_legs(&act->vessel);
                        }
                        break;
                    case SIM_TOUCH_ACT_SOLAR_TOGGLE: if (act) sim_vessel_toggle_solar(&act->vessel); break;
                    case SIM_TOUCH_ACT_WARP_DOWN:  sim_solar_step_warp(&world->solar, -1); break;
                    case SIM_TOUCH_ACT_WARP_UP:    sim_solar_step_warp(&world->solar,  1); break;
                    case SIM_TOUCH_ACT_VAB_OPEN:
                        sim_vab_open(vab, mods, act ? &act->vessel.bp : NULL, false);
                        sim_interact_close_menu(&interact);
                        touch.stick_active = false; touch.stick_x = 0.0f; touch.stick_y = 0.0f;
                        touch.roll_cmd = 0.0f; touch.thr_active = false;
                        break;
                    case SIM_TOUCH_ACT_MENU_OPEN:
                        sim_menu_open(menu, SIM_MENU_MAIN, mods);
                        touch.stick_active = false; touch.stick_x = 0.0f; touch.stick_y = 0.0f;
                        touch.roll_cmd = 0.0f; touch.thr_active = false;
                        break;
                    case SIM_TOUCH_ACT_THROTTLE_FULL:
                        if (act && act->vessel.is_rover) {
                            touch.rover_turbo_toggle = !touch.rover_turbo_toggle;
                            if (touch.rover_turbo_toggle) touch.rover_brake_toggle = false;
                        } else if (act) {
                            act->vessel.throttle = 1.0;
                        }
                        break;
                    case SIM_TOUCH_ACT_THROTTLE_CUT:
                        if (act && act->vessel.is_rover) {
                            touch.rover_brake_toggle = !touch.rover_brake_toggle;
                            touch.rover_turbo_toggle = false;
                        } else {
                            if (act) act->vessel.throttle = 0.0;
                            if (gnc.mode != SIM_GNC_OFF) sim_gnc_abort(&gnc);
                        }
                        break;
                    case SIM_TOUCH_ACT_IVA_EXIT:
                        interact.cam.mode = SIM_CAM_ORBIT;
                        break;
                    case SIM_TOUCH_ACT_IVA_VIEW_1: sim_iva_set_view_preset(iva, SIM_IVA_VIEW_OVERVIEW); break;
                    case SIM_TOUCH_ACT_IVA_VIEW_2: sim_iva_set_view_preset(iva, SIM_IVA_VIEW_CONSOLE); break;
                    case SIM_TOUCH_ACT_IVA_VIEW_3: sim_iva_set_view_preset(iva, SIM_IVA_VIEW_WINDOWS); break;
                    case SIM_TOUCH_ACT_IVA_VIEW_4: sim_iva_set_view_preset(iva, SIM_IVA_VIEW_HATCH_LOWER); break;
                    default: break;
                    }
                    act = sim_world_active(world);
                }
            } else if (e.type == SDL_FINGERMOTION && touch.enabled) {
                float ww = (float)app.swapchain_extent.width;
                float wh = (float)app.swapchain_extent.height;
                float fx = e.tfinger.x * ww;
                float fy = e.tfinger.y * wh;
                bool t_menu = sim_menu_is_open(menu);
                bool t_vab  = (!t_menu && vab->open);
                bool t_crash = replay->crash.active;
                bool t_flight = (!t_menu && !t_vab && !t_crash);
                bool t_iva = (t_flight && !vstate.map_view_active && interact.cam.mode == SIM_CAM_IVA);
                if (sb_drag.active != SB_TGT_NONE && sb_drag.by_touch &&
                    sb_drag.finger_id == (int64_t)e.tfinger.fingerId) {
                    ui_apply_scrollbar_value(sb_drag.active, fy, false, ww, wh, vstate.mobile_layout,
                                             vab, mods, &interact, world, &map_cam, iva,
                                             t_menu, t_vab, t_crash, vstate.map_view_active, t_iva);
                    dragging = false;
                    continue;
                }
                if (sim_touch_handle_finger_motion(&touch, (int64_t)e.tfinger.fingerId, fx, fy,
                                                   ww, wh, t_flight, vstate.map_view_active, t_iva)) {
                    dragging = false;
                }
            } else if (e.type == SDL_FINGERUP && touch.enabled) {
                if (sb_drag.active != SB_TGT_NONE && sb_drag.by_touch &&
                    sb_drag.finger_id == (int64_t)e.tfinger.fingerId) {
                    sb_drag.active = SB_TGT_NONE;
                }
                sim_touch_handle_finger_up(&touch, (int64_t)e.tfinger.fingerId);
            } else if (e.type == SDL_WINDOWEVENT) {
                if (e.window.event == SDL_WINDOWEVENT_RESIZED ||
                    e.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                    app.framebuffer_resized = true;
                }
            } else if (e.type == SDL_KEYDOWN) {
                SDL_Keycode key = e.key.keysym.sym;
                SDL_Keymod mod = SDL_GetModState();
                bool shift = ((mod & KMOD_SHIFT) != 0);

                if (sim_menu_is_open(menu)) {
                    char ch = sdl_key_to_text_char(key, shift);
                    if (ch != 0) {
                        SimMenuAction ma = sim_menu_handle_char(menu, ch);
                        if (ma == SIM_MENU_ACT_QUIT) running = false;
                    }
                    continue;
                }
                if (vab->open) {
                    char ch = sdl_key_to_text_char(key, shift);
                    if (ch != 0) {
                        SimVabEventKind vev = sim_vab_handle_char(vab, mods, ch);
                        if (vev == SIM_VAB_EVT_EXIT) sim_vab_close(vab);
                    }
                    continue;
                }
                if (replay->crash.active) {
                    if (key == SDLK_SPACE || key == SDLK_ESCAPE) {
                        sim_replay_skip_intro(replay);
                    }
                    continue;
                }

                if (sim_gnc_is_typing(&gnc)) {
                    char ch = sdl_key_to_gnc_char(key);
                    if (ch != 0) sim_gnc_handle_char(&gnc, world, ch);
                    continue;
                }

                if (key == SDLK_ESCAPE) {
                    if (interact.menu.open) {
                        sim_interact_close_menu(&interact);
                    } else if (gnc.open) {
                        sim_gnc_toggle(&gnc);
                    } else {
                        sim_menu_open(menu, SIM_MENU_MAIN, mods);
                    }
                } else if (key == SDLK_SPACE) {
                    if (act && act->vessel.is_rover) {
                        /* Handled continuously as rover handbrake */
                    } else if (act && act->vessel.state == SIM_FLIGHT_FLYING &&
                        act->vessel.stage_ignited &&
                        act->vessel.current_stage + 1 >= act->vessel.bp.stage_count &&
                        act->vessel.altitude_m < 25000.0 &&
                        sim_vessel_has_chute(&act->vessel) &&
                        (act->vessel.chute_state == SIM_CHUTE_STOWED ||
                         act->vessel.chute_state == SIM_CHUTE_REEFED)) {
                        sim_world_deploy_chute_active(world);
                    } else {
                        sim_world_stage_active(world);
                    }
                } else if (key == SDLK_z && act) {
                    act->vessel.throttle = 1.0;
                } else if (key == SDLK_x && act) {
                    act->vessel.throttle = 0.0;
                    if (gnc.mode != SIM_GNC_OFF) sim_gnc_abort(&gnc);
                } else if (key == SDLK_t && act) {
                    act->vessel.sas_damp = !act->vessel.sas_damp;
                } else if (key == SDLK_r && act) {
                    act->rcs.enabled = !act->rcs.enabled;
                } else if (key == SDLK_p) {
                    if (shift) {
                        world->solar.paused = !world->solar.paused;
                    } else if (act && act->vessel.state == SIM_FLIGHT_FLYING &&
                               sim_vessel_has_chute(&act->vessel)) {
                        if (!sim_world_deploy_chute_active(world)) {
                            world->solar.paused = !world->solar.paused;
                        }
                    } else {
                        world->solar.paused = !world->solar.paused;
                    }
                } else if (key == SDLK_PERIOD) {
                    sim_solar_step_warp(&world->solar, 1);
                } else if (key == SDLK_COMMA) {
                    sim_solar_step_warp(&world->solar, -1);
                } else if (key == SDLK_RIGHTBRACKET) {
                    sim_world_cycle_active(world, 1, true);
                    interact.cam.orbit_pan_y_m = 0.0;
                    act = sim_world_active(world);
                } else if (key == SDLK_LEFTBRACKET) {
                    sim_world_cycle_active(world, -1, true);
                    interact.cam.orbit_pan_y_m = 0.0;
                    act = sim_world_active(world);
                } else if (key == SDLK_BACKSPACE) {
                    world->solar.warp_index = 0;
                    world->solar.paused = false;
                    interact.warp_to_active = false;
                } else if (key == SDLK_m) {
                    vstate.map_view_active = !vstate.map_view_active;
                    sim_interact_close_menu(&interact);
                    if (vstate.map_view_active && act) {
                        focus_map_on_body(&map_cam, &world->solar, &vstate, act->vessel.soi_body, true);
                    }
                } else if (key == SDLK_c) {
                    if (shift) {
                        vstate.show_clouds_lights = !vstate.show_clouds_lights;
                    } else if (!vstate.map_view_active) {
                        SimFlightCamMode nm = sim_interact_cycle_camera(&interact, world, vstate.last_cam_pos_m);
                        if (nm == SIM_CAM_IVA) {
                            sim_iva_reset_look(iva);
                            if (gnc.open) sim_gnc_toggle(&gnc); /* Use in-cockpit 3D laptop MFD! */
                        }
                    }
                } else if (key == SDLK_u) {
                    interact.show_vessel_list = !interact.show_vessel_list;
                } else if (key == SDLK_F10) {
                    sim_gnc_toggle(&gnc);
                } else if (key == SDLK_k) {
                    if (shift) {
                        vstate.enable_detail = !vstate.enable_detail;
                    } else if (!act || !act->rcs.enabled) {
                        sim_gnc_toggle(&gnc);
                    }
                } else if (key == SDLK_h) {
                    if (shift) {
                        vstate.show_hud = !vstate.show_hud;
                    } else if (!act || !act->rcs.enabled) {
                        vstate.show_help = !vstate.show_help;
                    }
                } else if (key == SDLK_f) {
                    vstate.enable_shadows = !vstate.enable_shadows;
                } else if (key == SDLK_b) {
                    vstate.enable_bloom = !vstate.enable_bloom;
                } else if (key == SDLK_g) {
                    if (shift || !act || !sim_vessel_has_legs(&act->vessel)) {
                        vstate.show_atmosphere = !vstate.show_atmosphere;
                    } else {
                        sim_vessel_toggle_legs(&act->vessel);
                        sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.85f, 0.90f);
                    }
                } else if (key == SDLK_n && shift) {
                    vstate.enable_bump = !vstate.enable_bump;
                } else if (key == SDLK_l) {
                    if (shift) {
                        vstate.low_ambient = !vstate.low_ambient;
                    } else if (act && sim_vessel_has_solar(&act->vessel)) {
                        sim_vessel_toggle_solar(&act->vessel);
                        sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.85f, 1.15f);
                    }
                } else if (key == SDLK_o) {
                    vstate.show_orbits = !vstate.show_orbits;
                } else if (key == SDLK_v) {
                    if (vstate.map_view_active) {
                        vstate.visual_scale_mode = !vstate.visual_scale_mode;
                    } else {
                        sim_vab_open(vab, mods, act ? &act->vessel.bp : NULL, false);
                        sim_interact_close_menu(&interact);
                    }
                } else if (key == SDLK_F4) {
                    /* Switch between independent saved worlds without restarting */
                    sim_world_save(world, "worlds");
                    vstate.world_slot_idx = (vstate.world_slot_idx + 1) % 3;
                    if (!sim_world_load(world, "worlds", WORLD_SLOTS[vstate.world_slot_idx])) {
                        sim_world_init(world, WORLD_SLOTS[vstate.world_slot_idx], vstate.world_slot_idx);
                    }
                    sim_gnc_abort(&gnc);
                    sim_interact_close_menu(&interact);
                    act = sim_world_active(world);
                    fprintf(stdout, "[WORLD] Active world switched to '%s' (%u entities)\n",
                            world->name, sim_world_count_active(world));
                } else if (key == SDLK_F5) {
                    sim_replay_record_anchor(replay, world, SIM_ANCHOR_QUICKSAVE, "QUICKSAVE (F5)");
                    if (sim_world_save(world, "worlds")) {
                        fprintf(stdout, "[WORLD] Saved worlds/%s/world.dat (%u entities)\n",
                                world->name, sim_world_count_active(world));
                    }
                } else if (key == SDLK_F9) {
                    if (sim_world_load(world, "worlds", world->name)) {
                        sim_gnc_abort(&gnc);
                        sim_interact_close_menu(&interact);
                        act = sim_world_active(world);
                        fprintf(stdout, "[WORLD] Loaded worlds/%s/world.dat (%u entities)\n",
                                world->name, sim_world_count_active(world));
                    }
                } else if (key == SDLK_F1 || key == SDLK_F2 || key == SDLK_F3) {
                    int32_t preset = (key == SDLK_F1) ? (shift ? 9 : 0)
                                   : ((key == SDLK_F2) ? (shift ? 10 : 1) : (shift ? 3 : 2));
                    world->solar.warp_index = 0;
                    vstate.pad_body = SIM_BODY_EARTH;
                    sim_gnc_abort(&gnc);
                    sim_world_spawn_on_pad(world, SIM_BODY_EARTH, preset, NULL, true);
                    vstate.map_view_active = false;
                    interact.cam.mode = SIM_CAM_ORBIT;
                    interact.cam.orbit_dist_m = (preset == 1 || preset == 9) ? 155.0 : ((preset == 2 || preset == 10) ? 82.0 : 105.0);
                    act = sim_world_active(world);
                } else if (key == SDLK_F6) {
                    int32_t preset = act ? act->vessel.preset_idx : 0;
                    world->solar.warp_index = 0;
                    vstate.pad_body = SIM_BODY_EARTH;
                    sim_gnc_abort(&gnc);
                    if (shift) {
                        sim_world_init(world, world->name, preset);
                    } else {
                        sim_world_spawn_on_pad(world, SIM_BODY_EARTH, preset, NULL, true);
                    }
                    vstate.map_view_active = false;
                    interact.cam.mode = SIM_CAM_ORBIT;
                    interact.cam.orbit_dist_m = (preset == 1) ? 145.0 : 105.0;
                    act = sim_world_active(world);
                } else if (key == SDLK_F7) {
                    int32_t preset = act ? act->vessel.preset_idx : 0;
                    world->solar.warp_index = 0;
                    sim_gnc_abort(&gnc);
                    sim_world_spawn_in_orbit(world, SIM_BODY_EARTH, 250000.0, preset, NULL, true);
                    vstate.map_view_active = false;
                    interact.cam.mode = SIM_CAM_ORBIT;
                    interact.cam.orbit_dist_m = 48.0;
                    act = sim_world_active(world);
                } else if (key == SDLK_F8) {
                    int32_t preset = act ? act->vessel.preset_idx : 0;
                    world->solar.warp_index = 0;
                    sim_gnc_abort(&gnc);
                    sim_world_spawn_in_orbit(world, SIM_BODY_MOON, 100000.0, preset, NULL, true);
                    vstate.map_view_active = false;
                    interact.cam.mode = SIM_CAM_ORBIT;
                    interact.cam.orbit_dist_m = 48.0;
                    act = sim_world_active(world);
                } else if (key == SDLK_F11) {
                    fullscreen = !fullscreen;
                    SDL_SetWindowFullscreen(app.window, fullscreen ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0);
                } else if (vstate.map_view_active) {
                    if (key == SDLK_TAB) {
                        int delta = shift ? -1 : 1;
                        focus_map_on_body(&map_cam, &world->solar, &vstate, vstate.focus_body + delta, true);
                    } else if (key >= SDLK_0 && key <= SDLK_8) {
                        focus_map_on_body(&map_cam, &world->solar, &vstate, (int32_t)(key - SDLK_0), true);
                    } else if (key == SDLK_9) {
                        focus_map_on_body(&map_cam, &world->solar, &vstate, SIM_BODY_MOON, true);
                    }
                } else if (interact.cam.mode == SIM_CAM_IVA && act) {
                    if (key == SDLK_1)      sim_iva_set_view_preset(iva, SIM_IVA_VIEW_OVERVIEW);
                    else if (key == SDLK_2) sim_iva_set_view_preset(iva, SIM_IVA_VIEW_CONSOLE);
                    else if (key == SDLK_3) sim_iva_set_view_preset(iva, SIM_IVA_VIEW_WINDOWS);
                    else if (key == SDLK_4) sim_iva_set_view_preset(iva, SIM_IVA_VIEW_HATCH_LOWER);
                }
            } else if (e.type == SDL_MOUSEBUTTONDOWN &&
                       (e.button.button == SDL_BUTTON_RIGHT || e.button.button == SDL_BUTTON_MIDDLE)) {
                iva_look_drag = true;
                mouse_x = e.button.x;
                mouse_y = e.button.y;
            } else if (e.type == SDL_MOUSEBUTTONUP &&
                       (e.button.button == SDL_BUTTON_RIGHT || e.button.button == SDL_BUTTON_MIDDLE)) {
                iva_look_drag = false;
                mouse_x = e.button.x;
                mouse_y = e.button.y;
            } else if (e.type == SDL_MOUSEBUTTONDOWN && e.button.button == SDL_BUTTON_LEFT) {
                if (sim_touch_is_ui_busy(&touch)) continue;
                scale_mouse_to_drawable(app.window, app.swapchain_extent, e.button.x, e.button.y, &mouse_x, &mouse_y);
                {
                    float ww = (float)app.swapchain_extent.width;
                    float wh = (float)app.swapchain_extent.height;
                    bool m_menu = sim_menu_is_open(menu);
                    bool m_vab  = (!m_menu && vab->open);
                    bool m_crash = replay->crash.active;
                    bool m_iva  = (!m_menu && !m_vab && !m_crash && !vstate.map_view_active && interact.cam.mode == SIM_CAM_IVA);
                    SimScrollTarget hit_sb = ui_hit_any_scrollbar((float)mouse_x, (float)mouse_y, 3.0f,
                                                                  ww, wh, vstate.mobile_layout,
                                                                  m_menu, m_vab, m_crash, vstate.map_view_active, m_iva);
                    if (hit_sb != SB_TGT_NONE) {
                        sb_drag.active = hit_sb;
                        sb_drag.by_touch = false;
                        dragging = false;
                        interact.lmb_down = false;
                        ui_apply_scrollbar_value(hit_sb, (float)mouse_y, true, ww, wh, vstate.mobile_layout,
                                                 vab, mods, &interact, world, &map_cam, iva,
                                                 m_menu, m_vab, m_crash, vstate.map_view_active, m_iva);
                        continue;
                    }
                }
                dragging = true;
                interact.lmb_down = true;
                interact.lmb_down_x = (float)mouse_x;
                interact.lmb_down_y = (float)mouse_y;
            } else if (e.type == SDL_MOUSEBUTTONUP && e.button.button == SDL_BUTTON_LEFT) {
                if (sb_drag.active != SB_TGT_NONE && !sb_drag.by_touch) {
                    sb_drag.active = SB_TGT_NONE;
                    dragging = false;
                    interact.lmb_down = false;
                    continue;
                }
                bool was_down = interact.lmb_down;
                dragging = false;
                interact.lmb_down = false;
                scale_mouse_to_drawable(app.window, app.swapchain_extent, e.button.x, e.button.y, &mouse_x, &mouse_y);
                if (!was_down || sim_touch_is_ui_busy(&touch)) continue;
                float dx = (float)mouse_x - interact.lmb_down_x;
                float dy = (float)mouse_y - interact.lmb_down_y;
                float max_tap_d2 = vstate.mobile_layout ? 484.0f : 36.0f;
                if (dx * dx + dy * dy <= max_tap_d2) {
                    float ww = (float)app.swapchain_extent.width;
                    float wh = (float)app.swapchain_extent.height;
                    if (sim_menu_is_open(menu)) {
                        SimMenuAction ma = sim_menu_handle_click(menu, mods, audio, (float)mouse_x, (float)mouse_y, ww, wh);
                        if (ma == SIM_MENU_ACT_QUIT) {
                            running = false;
                        } else if (ma == SIM_MENU_ACT_OPEN_VAB) {
                            sim_vab_open(vab, mods, act ? &act->vessel.bp : NULL, false);
                        } else if (ma == SIM_MENU_ACT_LOAD_WORLD) {
                            if (sim_world_load(world, menu->worlds_root, menu->action_world_name)) {
                                sim_gnc_abort(&gnc);
                                sim_interact_close_menu(&interact);
                                sim_replay_reset(replay);
                                vstate.map_view_active = false;
                                act = sim_world_active(world);
                            }
                        } else if (ma == SIM_MENU_ACT_CREATE_WORLD) {
                            sim_world_init(world, menu->action_world_name, 0);
                            sim_world_set_difficulty(world, (int32_t)menu->new_difficulty);
                            sim_world_save(world, menu->worlds_root);
                            sim_gnc_abort(&gnc);
                            sim_interact_close_menu(&interact);
                            sim_replay_reset(replay);
                            vstate.map_view_active = false;
                            act = sim_world_active(world);
                        } else if (ma == SIM_MENU_ACT_LAUNCH_MISSION) {
                            sim_world_load_mission(world, menu->action_mission);
                            sim_world_set_difficulty(world, (int32_t)menu->new_difficulty);
                            sim_gnc_abort(&gnc);
                            sim_interact_close_menu(&interact);
                            sim_replay_reset(replay);
                            sim_touch_reset_holds(&touch);
                            touch.rover_brake_toggle = false;
                            touch.rover_turbo_toggle = false;
                            vstate.map_view_active = false;
                            interact.cam.mode = SIM_CAM_ORBIT;
                            interact.cam.orbit_pitch = 0.24;
                            act = sim_world_active(world);
                            if (act) {
                                if (act->vessel.is_rover) {
                                    interact.cam.orbit_dist_m = 9.5;
                                } else if (act->vessel.is_station) {
                                    interact.cam.orbit_dist_m = (act->vessel.station_variant == 0U) ? 46.0 : 30.0;
                                } else if (act->vessel.state == SIM_FLIGHT_LANDED) {
                                    interact.cam.orbit_dist_m = 112.0;
                                } else {
                                    interact.cam.orbit_dist_m = 44.0;
                                }
                            }
                        } else if (ma == SIM_MENU_ACT_SETTINGS_CHANGED) {
                            vstate.enable_shadows = (menu->settings.shadow_quality > 0);
                            vstate.enable_bloom   = menu->settings.bloom_enabled;
                            if (fullscreen != menu->settings.fullscreen) {
                                fullscreen = menu->settings.fullscreen;
                                SDL_SetWindowFullscreen(app.window, fullscreen ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0);
                            }
#ifndef __ANDROID__
                            if (!fullscreen) {
                                SDL_SetWindowSize(app.window, menu->settings.window_w, menu->settings.window_h);
                            }
#endif
                        }
                        if (mods->tex_reload_pending) {
                            reload_planet_textures(&app, &world->solar, mods);
                            sim_audio_reload_assets(audio, mods);
                            sim_mods_apply_solar_overrides(mods, &world->solar);
                            mods->tex_reload_pending = false;
                        }
                    } else if (vab->open) {
                        SimVabEventKind vev = sim_vab_handle_click(vab, mods, (float)mouse_x, (float)mouse_y, ww, wh);
                        if (vev == SIM_VAB_EVT_LAUNCH) {
                            SimCraftBlueprint bp_out;
                            char cname[SIM_VAB_NAME_MAX];
                            if (sim_vab_export_blueprint(vab, &bp_out, cname, sizeof(cname))) {
                                world->solar.warp_index = 0;
                                sim_gnc_abort(&gnc);
                                sim_world_spawn_blueprint(world, SIM_BODY_EARTH, &bp_out, cname, true);
                                sim_replay_reset(replay);
                                sim_vab_close(vab);
                                menu->has_active_session = true;
                                vstate.map_view_active = false;
                                interact.cam.mode = SIM_CAM_ORBIT;
                                interact.cam.orbit_pan_y_m = 0.0;
                                interact.cam.orbit_dist_m = fmax(48.0, vab->report.total_height_m * 1.65);
                                act = sim_world_active(world);
                            }
                        } else if (vev == SIM_VAB_EVT_EXIT) {
                            sim_vab_close(vab);
                        } else if (vev == SIM_VAB_EVT_NONE) {
                            if (sim_vab_pick_part(vab, (float)mouse_x, (float)mouse_y, ww, wh, vstate.last_fov_rad) >= 0) {
                                sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.80f, 1.08f);
                            }
                        }
                    } else if (replay->crash.active) {
                        SimCrashAction ca = sim_replay_handle_click(replay, (float)mouse_x, (float)mouse_y, ww, wh);
                        if (ca == SIM_CRASH_ACT_REWIND_15S) {
                            sim_replay_rewind_seconds(replay, world, 15.0);
                            sim_gnc_abort(&gnc);
                            act = sim_world_active(world);
                        } else if (ca == SIM_CRASH_ACT_LOAD_ANCHOR) {
                            sim_replay_restore_last_anchor(replay, world, NULL, 0);
                            sim_gnc_abort(&gnc);
                            act = sim_world_active(world);
                        } else if (ca == SIM_CRASH_ACT_REVERT_PAD) {
                            sim_replay_clear_crash(replay);
                            world->solar.warp_index = 0;
                            sim_gnc_abort(&gnc);
                            sim_world_spawn_on_pad(world, SIM_BODY_EARTH, 0, NULL, true);
                            sim_replay_reset(replay);
                            vstate.map_view_active = false;
                            act = sim_world_active(world);
                        } else if (ca == SIM_CRASH_ACT_OPEN_VAB) {
                            sim_replay_clear_crash(replay);
                            sim_vab_open(vab, mods, NULL, false);
                        }
                    } else if (!vstate.map_view_active && interact.cam.mode == SIM_CAM_IVA && act &&
                               sim_iva_handle_click(iva, world, &gnc, (float)mouse_x, (float)mouse_y, ww, wh) != SIM_IVA_EVT_NONE) {
                        sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.85f, 1.0f);
                        act = sim_world_active(world);
                    } else if (!sim_gnc_handle_click(&gnc, world, (float)mouse_x, (float)mouse_y, ww, wh)) {
                        SimInteractEvent iev = {0};
                        if (sim_interact_handle_click(&interact, world,
                                                      (float)mouse_x, (float)mouse_y, ww, wh,
                                                      vstate.map_view_active,
                                                      vstate.last_cam_pos_m, &vstate.last_view_mat,
                                                      &vstate.last_vp_macro, &vstate.last_vp_local,
                                                      vstate.last_fov_rad, vstate.last_render_scale,
                                                      &iev)) {
                            if (iev.action == SIM_ACT_CREATE_MANEUVER) {
                                sim_replay_record_anchor(replay, world, SIM_ANCHOR_PRE_MANEUVER, "PRE-MANEUVER");
                                sim_gnc_set_node_from_click(&gnc, world, iev.orbit_dt_s);
                            } else if (iev.action == SIM_ACT_GNC_DOCK_ENTITY) {
                                sim_replay_record_anchor(replay, world, SIM_ANCHOR_PRE_MANEUVER, "PRE-DOCKING");
                                sim_gnc_dock_target(&gnc, world);
                            } else if (iev.action == SIM_ACT_FOCUS_BODY && iev.body_idx >= 0) {
                                focus_map_on_body(&map_cam, &world->solar, &vstate, iev.body_idx, true);
                            }
                            act = sim_world_active(world);
                        }
                    }
                }
            } else if (e.type == SDL_MOUSEMOTION) {
                scale_mouse_to_drawable(app.window, app.swapchain_extent, e.motion.x, e.motion.y, &mouse_x, &mouse_y);
                if (sb_drag.active != SB_TGT_NONE && !sb_drag.by_touch) {
                    float ww = (float)app.swapchain_extent.width;
                    float wh = (float)app.swapchain_extent.height;
                    bool m_menu = sim_menu_is_open(menu);
                    bool m_vab  = (!m_menu && vab->open);
                    bool m_crash = replay->crash.active;
                    bool m_iva  = (!m_menu && !m_vab && !m_crash && !vstate.map_view_active && interact.cam.mode == SIM_CAM_IVA);
                    ui_apply_scrollbar_value(sb_drag.active, (float)mouse_y, false, ww, wh, vstate.mobile_layout,
                                             vab, mods, &interact, world, &map_cam, iva,
                                             m_menu, m_vab, m_crash, vstate.map_view_active, m_iva);
                    continue;
                }
                if (!sim_menu_is_open(menu) && !sim_touch_is_ui_busy(&touch)) {
                    if (vab->open && iva_look_drag) {
                        /* RMB / MMB drag up/down pans hangar camera smoothly along rocket height! */
                        double pan_scale = 0.065 * fmax(vab->cam_dist_m / 36.0, 0.35);
                        sim_vab_cam_pan_y(vab, (double)e.motion.yrel * pan_scale);
                    } else if (vab->open && dragging) {
                        sim_vab_cam_orbit(vab, (double)e.motion.xrel, (double)e.motion.yrel);
                    } else if (vstate.map_view_active && iva_look_drag) {
                        /* RMB / MMB drag pans MAP camera freely in screen plane! */
                        sim_camera_pan(&map_cam, (double)e.motion.xrel, (double)e.motion.yrel);
                    } else if (vstate.map_view_active && dragging) {
                        sim_camera_orbit(&map_cam, -(double)e.motion.xrel * 0.005, (double)e.motion.yrel * 0.005);
                    } else if (!replay->crash.active) {
                        if (interact.cam.mode == SIM_CAM_IVA && (iva_look_drag || dragging)) {
                            sim_iva_mouse_look(iva, (double)e.motion.xrel, (double)e.motion.yrel);
                        } else if (interact.cam.mode != SIM_CAM_IVA && iva_look_drag) {
                            /* RMB / MMB drag up/down pans flight camera smoothly along rocket height! */
                            sim_cam_ctrl_pan_y(&interact.cam, world, (double)e.motion.yrel);
                        } else if (interact.cam.mode != SIM_CAM_IVA && dragging) {
                            sim_cam_ctrl_mouse_look(&interact.cam, (double)e.motion.xrel, (double)e.motion.yrel);
                        }
                    }
                }
            } else if (e.type == SDL_MOUSEWHEEL && !sim_menu_is_open(menu)) {
                if (vab->open) {
                    sim_vab_cam_zoom(vab, (double)e.wheel.y);
                } else if (vstate.map_view_active) {
                    if (e.wheel.y > 0) sim_camera_zoom(&map_cam, 0.85);
                    if (e.wheel.y < 0) sim_camera_zoom(&map_cam, 1.18);
                } else if (!replay->crash.active) {
                    if (interact.cam.mode == SIM_CAM_IVA) {
                        sim_iva_mouse_zoom(iva, (double)e.wheel.y);
                    } else {
                        sim_cam_ctrl_zoom(&interact.cam, (double)e.wheel.y);
                    }
                }
            }
        }

        if (app.app_terminating) {
            running = false;
            break;
        }
        if (app_paused || app.surface_paused) {
            SDL_Delay(25);
            last_tick = SDL_GetPerformanceCounter();
            continue;
        }

        /* Apply 2-finger pinch-to-zoom & 2-finger pan (mobile RMB equivalent!) across VAB, Map & Flight */
        float pinch_z = sim_touch_consume_zoom(&touch);
        if (fabsf(pinch_z) > 1e-4f && !sim_menu_is_open(menu)) {
            if (vab->open) {
                sim_vab_cam_zoom(vab, (double)pinch_z);
            } else if (vstate.map_view_active) {
                sim_camera_zoom(&map_cam, pow(0.86, (double)pinch_z));
            } else if (!replay->crash.active) {
                if (interact.cam.mode == SIM_CAM_IVA) sim_iva_mouse_zoom(iva, (double)pinch_z * 1.4);
                else sim_cam_ctrl_zoom(&interact.cam, (double)pinch_z);
            }
        }
        float pan_dx = 0.0f, pan_dy = 0.0f;
        if (sim_touch_consume_pan(&touch, &pan_dx, &pan_dy) && !sim_menu_is_open(menu)) {
            if (vab->open) {
                double pan_scale = 0.065 * fmax(vab->cam_dist_m / 36.0, 0.35);
                sim_vab_cam_pan_y(vab, (double)pan_dy * pan_scale);
            } else if (vstate.map_view_active) {
                sim_camera_pan(&map_cam, (double)pan_dx, (double)pan_dy);
            } else if (!replay->crash.active) {
                if (interact.cam.mode == SIM_CAM_IVA) sim_iva_mouse_look(iva, (double)pan_dx, (double)pan_dy);
                else sim_cam_ctrl_pan_y(&interact.cam, world, (double)pan_dy);
            }
        }

        const uint8_t *keys = SDL_GetKeyboardState(NULL);
        SimControlInput ctl;
        memset(&ctl, 0, sizeof(ctl));

        bool in_menu = sim_menu_is_open(menu);
        bool in_vab  = (!in_menu && vab->open);
        bool in_flight = (!in_menu && !in_vab);
        if (in_vab && !vab->editing_name) {
            if (keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP])   sim_vab_cam_pan_y(vab,  24.0 * dt);
            if (keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN]) sim_vab_cam_pan_y(vab, -24.0 * dt);
            if (keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT])  sim_vab_cam_orbit(vab, -160.0 * dt, 0.0);
            if (keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT]) sim_vab_cam_orbit(vab,  160.0 * dt, 0.0);
        }

        bool free_cam = (in_flight && !vstate.map_view_active && interact.cam.mode == SIM_CAM_FREE);
        if (in_flight && !replay->crash.active && !sim_gnc_is_typing(&gnc)) {
            if (free_cam) {
                double f_in = 0.0, r_in = 0.0, u_in = 0.0;
                if (keys[SDL_SCANCODE_W]) f_in += 1.0;
                if (keys[SDL_SCANCODE_S]) f_in -= 1.0;
                if (keys[SDL_SCANCODE_D]) r_in += 1.0;
                if (keys[SDL_SCANCODE_A]) r_in -= 1.0;
                if (keys[SDL_SCANCODE_E]) u_in += 1.0;
                if (keys[SDL_SCANCODE_Q]) u_in -= 1.0;
                bool boost = (keys[SDL_SCANCODE_LSHIFT] || keys[SDL_SCANCODE_RSHIFT]);
                sim_cam_ctrl_step_free(&interact.cam, world, dt, f_in, r_in, u_in, boost);
            } else {
                if (keys[SDL_SCANCODE_W]) ctl.pitch += 1.0;
                if (keys[SDL_SCANCODE_S]) ctl.pitch -= 1.0;
                if (keys[SDL_SCANCODE_A]) ctl.yaw   += 1.0;
                if (keys[SDL_SCANCODE_D]) ctl.yaw   -= 1.0;
                if (keys[SDL_SCANCODE_Q]) ctl.roll  += 1.0;
                if (keys[SDL_SCANCODE_E]) ctl.roll  -= 1.0;

                if (act && act->rcs.enabled) {
                    if (keys[SDL_SCANCODE_L]) ctl.trans_x += 1.0;
                    if (keys[SDL_SCANCODE_J]) ctl.trans_x -= 1.0;
                    if (keys[SDL_SCANCODE_H]) ctl.trans_y += 1.0;
                    if (keys[SDL_SCANCODE_N]) ctl.trans_y -= 1.0;
                    if (keys[SDL_SCANCODE_I]) ctl.trans_z += 1.0;
                    if (keys[SDL_SCANCODE_K]) ctl.trans_z -= 1.0;
                }

                if (act && act->vessel.is_rover) {
                    if (keys[SDL_SCANCODE_SPACE]) ctl.roll = 1.0;
                    if (keys[SDL_SCANCODE_LSHIFT] || keys[SDL_SCANCODE_RSHIFT]) ctl.trans_y = 1.0;
                } else if (act) {
                    if (keys[SDL_SCANCODE_LSHIFT] || keys[SDL_SCANCODE_RSHIFT]) {
                        act->vessel.throttle += 0.55 * dt;
                        if (act->vessel.throttle > 1.0) act->vessel.throttle = 1.0;
                    }
                    if (keys[SDL_SCANCODE_LCTRL] || keys[SDL_SCANCODE_RCTRL]) {
                        act->vessel.throttle -= 0.55 * dt;
                        if (act->vessel.throttle < 0.0) act->vessel.throttle = 0.0;
                    }
                }
            }

            if (vstate.map_view_active) {
                if (keys[SDL_SCANCODE_LEFT])   sim_camera_orbit(&map_cam, -1.2 * dt, 0.0);
                if (keys[SDL_SCANCODE_RIGHT])  sim_camera_orbit(&map_cam,  1.2 * dt, 0.0);
                if (keys[SDL_SCANCODE_UP])     sim_camera_orbit(&map_cam,  0.0,  1.0 * dt);
                if (keys[SDL_SCANCODE_DOWN])   sim_camera_orbit(&map_cam,  0.0, -1.0 * dt);
                if (keys[SDL_SCANCODE_EQUALS]) sim_camera_zoom(&map_cam, pow(0.3, dt));
                if (keys[SDL_SCANCODE_MINUS])  sim_camera_zoom(&map_cam, pow(3.3, dt));
            } else {
                if (interact.cam.mode == SIM_CAM_IVA) {
                    if (keys[SDL_SCANCODE_LEFT])  sim_iva_mouse_look(iva, -220.0 * dt, 0.0);
                    if (keys[SDL_SCANCODE_RIGHT]) sim_iva_mouse_look(iva,  220.0 * dt, 0.0);
                    if (keys[SDL_SCANCODE_UP])    sim_iva_mouse_look(iva,  0.0, -180.0 * dt);
                    if (keys[SDL_SCANCODE_DOWN])  sim_iva_mouse_look(iva,  0.0,  180.0 * dt);
                } else {
                    if (keys[SDL_SCANCODE_LEFT])   sim_cam_ctrl_mouse_look(&interact.cam,  220.0 * dt, 0.0);
                    if (keys[SDL_SCANCODE_RIGHT])  sim_cam_ctrl_mouse_look(&interact.cam, -220.0 * dt, 0.0);
                    if (keys[SDL_SCANCODE_UP])     sim_cam_ctrl_mouse_look(&interact.cam,  0.0,  180.0 * dt);
                    if (keys[SDL_SCANCODE_DOWN])   sim_cam_ctrl_mouse_look(&interact.cam,  0.0, -180.0 * dt);
                }
                if (interact.cam.mode == SIM_CAM_IVA) {
                    if (keys[SDL_SCANCODE_EQUALS]) sim_iva_mouse_zoom(iva,  8.0 * dt);
                    if (keys[SDL_SCANCODE_MINUS])  sim_iva_mouse_zoom(iva, -8.0 * dt);
                } else {
                    if (keys[SDL_SCANCODE_EQUALS]) sim_cam_ctrl_zoom(&interact.cam,  1.0 * dt * 8.0);
                    if (keys[SDL_SCANCODE_MINUS])  sim_cam_ctrl_zoom(&interact.cam, -1.0 * dt * 8.0);
                }
            }
        }

        if (in_flight && !replay->crash.active) {
            sim_touch_apply_controls(&touch, &ctl, act ? &act->vessel : NULL);
        }

        sim_menu_step(menu, world, dt, in_flight && !replay->crash.active);
        if (in_vab) sim_vab_step(vab, dt);

        if (in_flight) {
            sim_interact_update(&interact, world, (float)mouse_x, (float)mouse_y);
            if (!replay->crash.active) {
                sim_gnc_step(&gnc, world, dt, &ctl);
            }
            sim_world_step(world, &app.jobs, dt, &ctl);
            sim_replay_step(replay, world, dt, true);
            if (!vstate.map_view_active && interact.cam.mode == SIM_CAM_IVA && !replay->crash.active) {
                sim_iva_step(iva, world, &ctl, dt);
                sim_iva_update_hover(iva, (float)mouse_x, (float)mouse_y,
                                     (float)app.swapchain_extent.width,
                                     (float)app.swapchain_extent.height);
            }
        } else if (in_menu) {
            /* Keep sunlit Earth slowly rotating behind Main Menu */
            sim_solar_update(&world->solar, dt * 0.25);
        }

        /* Sync discrete WAV one-shot SFX & continuous loop mixer */
        if (world->stage_event_count != seen_stage_ev) {
            seen_stage_ev = world->stage_event_count;
            sim_audio_play_oneshot(audio, SIM_SND_PYRO_STAGE, 0.90f, 1.0f);
        }
        if (world->chute_event_count != seen_chute_ev) {
            seen_chute_ev = world->chute_event_count;
            sim_audio_play_oneshot(audio, SIM_SND_CHUTE_OPEN, 0.85f, 1.0f);
        }
        if (world->explosion_event_count != seen_expl_ev || replay->crash.just_triggered) {
            seen_expl_ev = world->explosion_event_count;
            sim_audio_play_oneshot(audio, SIM_SND_EXPLOSION, 1.00f, 1.0f);
        }
        act = sim_world_active(world);
        sim_audio_update_state(audio,
                               act ? &act->vessel : NULL,
                               act ? &act->rcs : NULL,
                               in_menu || in_vab,
                               vstate.map_view_active,
                               world->solar.paused,
                               replay->crash.active,
                               replay->crash.elapsed_s);

        map_cam.focus_pos_m = world->solar.bodies[vstate.focus_body].pos_m;
        vstate.main_sb_active = (sb_drag.active == SB_TGT_MAIN_CAM);

        if (app.render_mutex) SDL_LockMutex(app.render_mutex);
        bool ok_frame = draw_frame(&app, &map_cam, world, &interact, &gnc, mods, vab, replay, menu, iva, &touch, &vstate);
        if (app.render_mutex) SDL_UnlockMutex(app.render_mutex);
        if (!ok_frame) {
            break;
        }

        fps_frames++;
        fps_timer += dt;
        if (fps_timer >= 0.35) {
            vstate.fps = (double)fps_frames / fps_timer;
            act = sim_world_active(world);
            char title[256];
            snprintf(title, sizeof(title),
                     "OrbitSim [8.0 NextGen FINAL] | %.0f FPS | %s (%u) | %s | %s | Shd:%s | Blm:%s",
                     vstate.fps, world->name, sim_world_count_active(world),
                     in_menu ? "MENU" : (in_vab ? "VAB/SPH" : (act ? act->name : "CRATER")),
                     sim_cam_mode_name(interact.cam.mode),
                     vstate.enable_shadows ? "ON" : "OFF",
                     vstate.enable_bloom ? "ON" : "OFF");
            SDL_SetWindowTitle(app.window, title);
            fps_frames = 0;
            fps_timer = 0.0;
        }
    }

#ifdef __ANDROID__
    SDL_SetEventFilter(NULL, NULL);
#endif
    sim_world_save(world, "worlds");
    sim_settings_save(&menu->settings, menu->settings_path);
    sim_audio_shutdown(audio);
    vk_app_shutdown(&app);
    sim_iva_shutdown(iva);
    free(iva);
    free(menu);
    free(replay);
    free(audio);
    free(vab);
    free(mods);
    free(world);
    return 0;
}
