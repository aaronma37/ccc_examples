#include "ccc/plugin_cpp.hpp"
#include "vk_context.h"

#include <vulkan/vulkan.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <unordered_map>
#include <vector>

using namespace vk_context::v1;

namespace {

constexpr VkDeviceSize kStagingSizeBytes = 16ull * 1024ull * 1024ull; // 16 MB staging buffer

struct VkBufEntry {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize size = 0;
    void* mapped = nullptr;
    bool host_visible = false;
};

struct VkPipeEntry {
    VkDescriptorSetLayout desc_layout = VK_NULL_HANDLE;
    VkPipelineLayout pipe_layout = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE;
    uint32_t binding_count = 0;
    uint32_t push_const_bytes = 0;
};

} // namespace

struct VkContextService {
    static constexpr const char* kName = "vk_context_svc";
    static constexpr CccMemoryTier kTier = CCC_MEM_USES_HEAP;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_NON_DETERMINISTIC;
    static constexpr uint32_t kCaps = CCC_CAP_VULKAN_COMPUTE;

    static constexpr auto interfaces() {
        return ccc::interfaces(ccc::provides("vk_api", VK_CONTEXT_V1_CONTRACT_REF));
    }

    VkInstance instance = VK_NULL_HANDLE;
    VkPhysicalDevice phys_dev = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue compute_queue = VK_NULL_HANDLE;
    uint32_t compute_qfam = 0;
    VkCommandPool cmd_pool = VK_NULL_HANDLE;
    VkCommandBuffer cmd_buf = VK_NULL_HANDLE;
    VkCommandBuffer transfer_cmd = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    VkDescriptorPool desc_pool = VK_NULL_HANDLE;

    VkBuffer staging_buf = VK_NULL_HANDLE;
    VkDeviceMemory staging_mem = VK_NULL_HANDLE;
    void* staging_mapped = nullptr;

    VkPhysicalDeviceMemoryProperties mem_props{};
    VkDeviceInfo dev_info{};
    bool ready = false;
    bool wave32_supported = false;
    bool cmd_recording = false;
    uint32_t pending_dispatches = 0;
    int preferred_gpu_index = -1;

    uint64_t next_id = 1;
    std::unordered_map<uint64_t, VkBufEntry> buffers;
    std::unordered_map<uint64_t, VkPipeEntry> pipelines;

    uint32_t find_mem_type(uint32_t type_bits, VkMemoryPropertyFlags req) const {
        for (uint32_t i = 0; i < mem_props.memoryTypeCount; ++i) {
            if ((type_bits & (1u << i)) && ((mem_props.memoryTypes[i].propertyFlags & req) == req)) {
                return i;
            }
        }
        return UINT32_MAX;
    }

    bool init(ccc::Context& ctx, ccc::Config& cfg) {
        preferred_gpu_index = static_cast<int>(cfg.i64("gpu_index", -1));
        return ctx.provide<IVkContext>("vk_api", this);
    }

    bool on_thread_start(ccc::Context& ctx) {
        VkApplicationInfo app{};
        app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
        app.pApplicationName = "ccc_vk_compute_core";
        app.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
        app.pEngineName = "ccc";
        app.engineVersion = VK_MAKE_VERSION(1, 0, 0);
        app.apiVersion = VK_API_VERSION_1_3;

        VkInstanceCreateInfo ici{};
        ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
        ici.pApplicationInfo = &app;

        if (vkCreateInstance(&ici, nullptr, &instance) != VK_SUCCESS) {
            ctx.error("vk_context_svc: vkCreateInstance failed");
            return false;
        }

        uint32_t dev_count = 0;
        vkEnumeratePhysicalDevices(instance, &dev_count, nullptr);
        if (dev_count == 0) {
            ctx.error("vk_context_svc: no Vulkan physical devices found");
            return false;
        }
        std::vector<VkPhysicalDevice> devs(dev_count);
        vkEnumeratePhysicalDevices(instance, &dev_count, devs.data());

        int best_score = -1;
        VkPhysicalDeviceProperties best_props{};
        uint32_t best_qfam = 0;
        bool best_wave32 = false;
        uint32_t best_subgroup_size = 32;

        for (uint32_t d = 0; d < dev_count; ++d) {
            if (preferred_gpu_index >= 0 && static_cast<int>(d) != preferred_gpu_index) continue;

            VkPhysicalDeviceSubgroupSizeControlProperties sg_ctrl_props{};
            sg_ctrl_props.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SUBGROUP_SIZE_CONTROL_PROPERTIES;

            VkPhysicalDeviceSubgroupProperties sg_props{};
            sg_props.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SUBGROUP_PROPERTIES;
            sg_props.pNext = &sg_ctrl_props;

            VkPhysicalDeviceProperties2 props2{};
            props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            props2.pNext = &sg_props;
            vkGetPhysicalDeviceProperties2(devs[d], &props2);

            uint32_t qf_count = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(devs[d], &qf_count, nullptr);
            std::vector<VkQueueFamilyProperties> qfs(qf_count);
            vkGetPhysicalDeviceQueueFamilyProperties(devs[d], &qf_count, qfs.data());

            uint32_t chosen_qf = UINT32_MAX;
            for (uint32_t q = 0; q < qf_count; ++q) {
                if (qfs[q].queueFlags & VK_QUEUE_COMPUTE_BIT) {
                    chosen_qf = q;
                    // Prefer dedicated compute queue if available
                    if ((qfs[q].queueFlags & VK_QUEUE_GRAPHICS_BIT) == 0) break;
                }
            }
            if (chosen_qf == UINT32_MAX) continue;

            VkPhysicalDeviceVulkan13Features feat13{};
            feat13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
            VkPhysicalDeviceFeatures2 feat2{};
            feat2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
            feat2.pNext = &feat13;
            vkGetPhysicalDeviceFeatures2(devs[d], &feat2);

            const bool supports_wave32 =
                feat13.subgroupSizeControl &&
                feat13.computeFullSubgroups &&
                (sg_ctrl_props.requiredSubgroupSizeStages & VK_SHADER_STAGE_COMPUTE_BIT) != 0 &&
                sg_ctrl_props.minSubgroupSize <= 32 &&
                sg_ctrl_props.maxSubgroupSize >= 32;

            int score = 0;
            if (props2.properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score += 1000;
            else if (props2.properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score += 500;
            else score += 100;
            if (supports_wave32) score += 200;

            if (score > best_score) {
                best_score = score;
                phys_dev = devs[d];
                best_props = props2.properties;
                best_qfam = chosen_qf;
                best_wave32 = supports_wave32;
                best_subgroup_size = supports_wave32 ? 32u : sg_props.subgroupSize;
            }
        }

        if (phys_dev == VK_NULL_HANDLE) {
            ctx.error("vk_context_svc: no suitable compute device found");
            return false;
        }

        compute_qfam = best_qfam;
        wave32_supported = best_wave32;
        vkGetPhysicalDeviceMemoryProperties(phys_dev, &mem_props);

        float q_prio = 1.0f;
        VkDeviceQueueCreateInfo qci{};
        qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        qci.queueFamilyIndex = compute_qfam;
        qci.queueCount = 1;
        qci.pQueuePriorities = &q_prio;

        VkPhysicalDeviceVulkan13Features enable13{};
        enable13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        if (wave32_supported) {
            enable13.subgroupSizeControl = VK_TRUE;
            enable13.computeFullSubgroups = VK_TRUE;
        }

        VkDeviceCreateInfo dci{};
        dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        dci.pNext = wave32_supported ? &enable13 : nullptr;
        dci.queueCreateInfoCount = 1;
        dci.pQueueCreateInfos = &qci;

        if (vkCreateDevice(phys_dev, &dci, nullptr, &device) != VK_SUCCESS) {
            ctx.error("vk_context_svc: vkCreateDevice failed");
            return false;
        }

        vkGetDeviceQueue(device, compute_qfam, 0, &compute_queue);

        VkCommandPoolCreateInfo cpci{};
        cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        cpci.queueFamilyIndex = compute_qfam;
        if (vkCreateCommandPool(device, &cpci, nullptr, &cmd_pool) != VK_SUCCESS) {
            ctx.error("vk_context_svc: vkCreateCommandPool failed");
            return false;
        }

        VkCommandBufferAllocateInfo cbai{};
        cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cbai.commandPool = cmd_pool;
        cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cbai.commandBufferCount = 2;
        VkCommandBuffer cbs[2]{};
        if (vkAllocateCommandBuffers(device, &cbai, cbs) != VK_SUCCESS) {
            ctx.error("vk_context_svc: vkAllocateCommandBuffers failed");
            return false;
        }
        cmd_buf = cbs[0];
        transfer_cmd = cbs[1];

        VkFenceCreateInfo fci{};
        fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        if (vkCreateFence(device, &fci, nullptr, &fence) != VK_SUCCESS) {
            ctx.error("vk_context_svc: vkCreateFence failed");
            return false;
        }

        VkDescriptorPoolSize pool_size{};
        pool_size.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        pool_size.descriptorCount = 1024;

        VkDescriptorPoolCreateInfo dpci{};
        dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpci.maxSets = 256;
        dpci.poolSizeCount = 1;
        dpci.pPoolSizes = &pool_size;
        if (vkCreateDescriptorPool(device, &dpci, nullptr, &desc_pool) != VK_SUCCESS) {
            ctx.error("vk_context_svc: vkCreateDescriptorPool failed");
            return false;
        }

        // Persistent host-visible staging buffer
        VkBufferCreateInfo sbci{};
        sbci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        sbci.size = kStagingSizeBytes;
        sbci.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        sbci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (vkCreateBuffer(device, &sbci, nullptr, &staging_buf) != VK_SUCCESS) {
            ctx.error("vk_context_svc: staging vkCreateBuffer failed");
            return false;
        }
        VkMemoryRequirements req{};
        vkGetBufferMemoryRequirements(device, staging_buf, &req);
        uint32_t mt = find_mem_type(req.memoryTypeBits,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        if (mt == UINT32_MAX) {
            ctx.error("vk_context_svc: no host-visible memory for staging buffer");
            return false;
        }
        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mt;
        if (vkAllocateMemory(device, &mai, nullptr, &staging_mem) != VK_SUCCESS ||
            vkBindBufferMemory(device, staging_buf, staging_mem, 0) != VK_SUCCESS ||
            vkMapMemory(device, staging_mem, 0, kStagingSizeBytes, 0, &staging_mapped) != VK_SUCCESS) {
            ctx.error("vk_context_svc: staging memory allocation/map failed");
            return false;
        }

        dev_info.subgroup_size = best_subgroup_size;
        dev_info.wave32_enforced = wave32_supported ? 1u : 0u;
        dev_info.max_workgroup_size_x = best_props.limits.maxComputeWorkGroupSize[0];
        dev_info.device_type = static_cast<uint32_t>(best_props.deviceType);
        ready = true;

        char msg[256];
        std::snprintf(msg, sizeof(msg),
            "vk_context_svc: initialized '%s' (API %u.%u, subgroup=%u, wave32_enforced=%u, qfam=%u)",
            best_props.deviceName,
            VK_VERSION_MAJOR(best_props.apiVersion),
            VK_VERSION_MINOR(best_props.apiVersion),
            dev_info.subgroup_size,
            dev_info.wave32_enforced,
            compute_qfam);
        ctx.info(msg);
        return true;
    }

    void on_thread_stop(ccc::Context&) {
        if (device != VK_NULL_HANDLE) {
            vkDeviceWaitIdle(device);
            for (auto& [id, p] : pipelines) {
                if (p.pipeline) vkDestroyPipeline(device, p.pipeline, nullptr);
                if (p.pipe_layout) vkDestroyPipelineLayout(device, p.pipe_layout, nullptr);
                if (p.desc_layout) vkDestroyDescriptorSetLayout(device, p.desc_layout, nullptr);
            }
            pipelines.clear();

            for (auto& [id, b] : buffers) {
                if (b.mapped) vkUnmapMemory(device, b.memory);
                if (b.buffer) vkDestroyBuffer(device, b.buffer, nullptr);
                if (b.memory) vkFreeMemory(device, b.memory, nullptr);
            }
            buffers.clear();

            if (staging_mapped) { vkUnmapMemory(device, staging_mem); staging_mapped = nullptr; }
            if (staging_buf) { vkDestroyBuffer(device, staging_buf, nullptr); staging_buf = VK_NULL_HANDLE; }
            if (staging_mem) { vkFreeMemory(device, staging_mem, nullptr); staging_mem = VK_NULL_HANDLE; }
            if (desc_pool) { vkDestroyDescriptorPool(device, desc_pool, nullptr); desc_pool = VK_NULL_HANDLE; }
            if (fence) { vkDestroyFence(device, fence, nullptr); fence = VK_NULL_HANDLE; }
            if (cmd_pool) { vkDestroyCommandPool(device, cmd_pool, nullptr); cmd_pool = VK_NULL_HANDLE; }
            vkDestroyDevice(device, nullptr);
            device = VK_NULL_HANDLE;
        }
        if (instance != VK_NULL_HANDLE) {
            vkDestroyInstance(instance, nullptr);
            instance = VK_NULL_HANDLE;
        }
        ready = false;
    }

    // ---- IVkContext implementation ----
    bool is_ready() { return ready; }

    bool get_device_info(VkDeviceInfo* out_info, size_t len) {
        if (!ready || !out_info || len == 0) return false;
        out_info[0] = dev_info;
        return true;
    }

    uint64_t create_buffer(VkBufferDesc desc) {
        if (!ready || desc.size_bytes == 0) return 0;
        const bool host_vis = (desc.usage_flags == 2u);

        VkBufferCreateInfo bci{};
        bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bci.size = desc.size_bytes;
        bci.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                    VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                    VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

        VkBufEntry entry{};
        entry.size = desc.size_bytes;
        entry.host_visible = host_vis;

        if (vkCreateBuffer(device, &bci, nullptr, &entry.buffer) != VK_SUCCESS) return 0;

        VkMemoryRequirements req{};
        vkGetBufferMemoryRequirements(device, entry.buffer, &req);

        VkMemoryPropertyFlags flags = host_vis
            ? (VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)
            : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
        uint32_t mt = find_mem_type(req.memoryTypeBits, flags);
        if (mt == UINT32_MAX) {
            mt = find_mem_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
            entry.host_visible = true;
        }
        if (mt == UINT32_MAX) {
            vkDestroyBuffer(device, entry.buffer, nullptr);
            return 0;
        }

        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = mt;
        if (vkAllocateMemory(device, &mai, nullptr, &entry.memory) != VK_SUCCESS ||
            vkBindBufferMemory(device, entry.buffer, entry.memory, 0) != VK_SUCCESS) {
            if (entry.memory) vkFreeMemory(device, entry.memory, nullptr);
            vkDestroyBuffer(device, entry.buffer, nullptr);
            return 0;
        }

        if (entry.host_visible) {
            if (vkMapMemory(device, entry.memory, 0, entry.size, 0, &entry.mapped) != VK_SUCCESS) {
                vkFreeMemory(device, entry.memory, nullptr);
                vkDestroyBuffer(device, entry.buffer, nullptr);
                return 0;
            }
            std::memset(entry.mapped, 0, static_cast<size_t>(entry.size));
        }

        const uint64_t id = next_id++;
        buffers.emplace(id, entry);
        return id;
    }

    bool destroy_buffer(uint64_t buf_id) {
        auto it = buffers.find(buf_id);
        if (it == buffers.end()) return false;
        vkDeviceWaitIdle(device);
        if (it->second.mapped) vkUnmapMemory(device, it->second.memory);
        if (it->second.buffer) vkDestroyBuffer(device, it->second.buffer, nullptr);
        if (it->second.memory) vkFreeMemory(device, it->second.memory, nullptr);
        buffers.erase(it);
        return true;
    }

    bool run_copy(VkBuffer src, VkDeviceSize src_off, VkBuffer dst, VkDeviceSize dst_off, VkDeviceSize bytes) {
        vkResetCommandBuffer(transfer_cmd, 0);
        VkCommandBufferBeginInfo bi{};
        bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        if (vkBeginCommandBuffer(transfer_cmd, &bi) != VK_SUCCESS) return false;
        VkBufferCopy region{src_off, dst_off, bytes};
        vkCmdCopyBuffer(transfer_cmd, src, dst, 1, &region);
        if (vkEndCommandBuffer(transfer_cmd) != VK_SUCCESS) return false;

        vkResetFences(device, 1, &fence);
        VkSubmitInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        si.commandBufferCount = 1;
        si.pCommandBuffers = &transfer_cmd;
        if (vkQueueSubmit(compute_queue, 1, &si, fence) != VK_SUCCESS) return false;
        vkWaitForFences(device, 1, &fence, VK_TRUE, UINT64_MAX);
        return true;
    }

    bool upload_words(uint64_t buf_id, uint64_t offset_bytes, const uint32_t* words, size_t count) {
        auto it = buffers.find(buf_id);
        if (!ready || it == buffers.end() || !words || count == 0) return false;
        const VkDeviceSize bytes = static_cast<VkDeviceSize>(count) * sizeof(uint32_t);
        if (offset_bytes + bytes > it->second.size) return false;

        if (it->second.mapped) {
            std::memcpy(static_cast<uint8_t*>(it->second.mapped) + offset_bytes, words, static_cast<size_t>(bytes));
            return true;
        }
        if (bytes > kStagingSizeBytes) return false;
        std::memcpy(staging_mapped, words, static_cast<size_t>(bytes));
        return run_copy(staging_buf, 0, it->second.buffer, offset_bytes, bytes);
    }

    bool download_words(uint64_t buf_id, uint64_t offset_bytes, uint32_t* out_words, size_t count) {
        auto it = buffers.find(buf_id);
        if (!ready || it == buffers.end() || !out_words || count == 0) return false;
        const VkDeviceSize bytes = static_cast<VkDeviceSize>(count) * sizeof(uint32_t);
        if (offset_bytes + bytes > it->second.size) return false;

        if (it->second.mapped) {
            std::memcpy(out_words, static_cast<const uint8_t*>(it->second.mapped) + offset_bytes, static_cast<size_t>(bytes));
            return true;
        }
        if (bytes > kStagingSizeBytes) return false;
        if (!run_copy(it->second.buffer, offset_bytes, staging_buf, 0, bytes)) return false;
        std::memcpy(out_words, staging_mapped, static_cast<size_t>(bytes));
        return true;
    }

    uint64_t create_compute_pipeline(
        const uint32_t* spirv_words, size_t word_count,
        uint32_t binding_count, uint32_t push_const_bytes, bool require_wave32)
    {
        if (!ready || !spirv_words || word_count == 0) return 0;

        VkShaderModuleCreateInfo smci{};
        smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
        smci.codeSize = word_count * sizeof(uint32_t);
        smci.pCode = spirv_words;
        VkShaderModule mod = VK_NULL_HANDLE;
        if (vkCreateShaderModule(device, &smci, nullptr, &mod) != VK_SUCCESS) return 0;

        std::vector<VkDescriptorSetLayoutBinding> bindings(binding_count);
        for (uint32_t i = 0; i < binding_count; ++i) {
            bindings[i].binding = i;
            bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            bindings[i].descriptorCount = 1;
            bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        }

        VkDescriptorSetLayoutCreateInfo dslci{};
        dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslci.bindingCount = binding_count;
        dslci.pBindings = bindings.data();

        VkPipeEntry entry{};
        entry.binding_count = binding_count;
        entry.push_const_bytes = push_const_bytes;

        if (vkCreateDescriptorSetLayout(device, &dslci, nullptr, &entry.desc_layout) != VK_SUCCESS) {
            vkDestroyShaderModule(device, mod, nullptr);
            return 0;
        }

        VkPushConstantRange pcr{};
        pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcr.offset = 0;
        pcr.size = push_const_bytes;

        VkPipelineLayoutCreateInfo plci{};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1;
        plci.pSetLayouts = &entry.desc_layout;
        plci.pushConstantRangeCount = (push_const_bytes > 0) ? 1u : 0u;
        plci.pPushConstantRanges = (push_const_bytes > 0) ? &pcr : nullptr;

        if (vkCreatePipelineLayout(device, &plci, nullptr, &entry.pipe_layout) != VK_SUCCESS) {
            vkDestroyDescriptorSetLayout(device, entry.desc_layout, nullptr);
            vkDestroyShaderModule(device, mod, nullptr);
            return 0;
        }

        VkPipelineShaderStageRequiredSubgroupSizeCreateInfo sg_req{};
        sg_req.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_REQUIRED_SUBGROUP_SIZE_CREATE_INFO;
        sg_req.requiredSubgroupSize = 32;

        VkPipelineShaderStageCreateInfo stage{};
        stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        stage.module = mod;
        stage.pName = "main";
        if (require_wave32 && wave32_supported) {
            stage.flags = VK_PIPELINE_SHADER_STAGE_CREATE_REQUIRE_FULL_SUBGROUPS_BIT;
            stage.pNext = &sg_req;
        }

        VkComputePipelineCreateInfo cpci{};
        cpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        cpci.stage = stage;
        cpci.layout = entry.pipe_layout;

        VkResult res = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &cpci, nullptr, &entry.pipeline);
        vkDestroyShaderModule(device, mod, nullptr);
        if (res != VK_SUCCESS) {
            vkDestroyPipelineLayout(device, entry.pipe_layout, nullptr);
            vkDestroyDescriptorSetLayout(device, entry.desc_layout, nullptr);
            return 0;
        }

        const uint64_t id = next_id++;
        pipelines.emplace(id, entry);
        return id;
    }

    bool destroy_pipeline(uint64_t pipe_id) {
        auto it = pipelines.find(pipe_id);
        if (it == pipelines.end()) return false;
        vkDeviceWaitIdle(device);
        if (it->second.pipeline) vkDestroyPipeline(device, it->second.pipeline, nullptr);
        if (it->second.pipe_layout) vkDestroyPipelineLayout(device, it->second.pipe_layout, nullptr);
        if (it->second.desc_layout) vkDestroyDescriptorSetLayout(device, it->second.desc_layout, nullptr);
        pipelines.erase(it);
        return true;
    }

    bool dispatch_compute(
        uint64_t pipe_id,
        const uint64_t* buf_ids, size_t buf_count,
        const uint32_t* push_words, size_t push_word_count,
        uint32_t gx, uint32_t gy, uint32_t gz)
    {
        auto pit = pipelines.find(pipe_id);
        if (!ready || pit == pipelines.end()) return false;
        const VkPipeEntry& pipe = pit->second;
        if (buf_count != pipe.binding_count) return false;

        if (!cmd_recording) {
            vkResetCommandBuffer(cmd_buf, 0);
            VkCommandBufferBeginInfo bi{};
            bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
            bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
            if (vkBeginCommandBuffer(cmd_buf, &bi) != VK_SUCCESS) return false;
            cmd_recording = true;
            pending_dispatches = 0;
        } else if (pending_dispatches > 0) {
            VkMemoryBarrier mb{};
            mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
            mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
            mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
            vkCmdPipelineBarrier(
                cmd_buf,
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                0, 1, &mb, 0, nullptr, 0, nullptr);
        }

        VkDescriptorSetAllocateInfo dsai{};
        dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        dsai.descriptorPool = desc_pool;
        dsai.descriptorSetCount = 1;
        dsai.pSetLayouts = &pipe.desc_layout;
        VkDescriptorSet dset = VK_NULL_HANDLE;
        if (vkAllocateDescriptorSets(device, &dsai, &dset) != VK_SUCCESS) return false;

        std::vector<VkDescriptorBufferInfo> binfos(buf_count);
        std::vector<VkWriteDescriptorSet> writes(buf_count);
        for (size_t i = 0; i < buf_count; ++i) {
            auto bit = buffers.find(buf_ids[i]);
            if (bit == buffers.end()) return false;
            binfos[i] = {bit->second.buffer, 0, bit->second.size};
            writes[i] = {};
            writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            writes[i].dstSet = dset;
            writes[i].dstBinding = static_cast<uint32_t>(i);
            writes[i].descriptorCount = 1;
            writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            writes[i].pBufferInfo = &binfos[i];
        }
        vkUpdateDescriptorSets(device, static_cast<uint32_t>(writes.size()), writes.data(), 0, nullptr);

        vkCmdBindPipeline(cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, pipe.pipeline);
        vkCmdBindDescriptorSets(cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, pipe.pipe_layout, 0, 1, &dset, 0, nullptr);
        if (pipe.push_const_bytes > 0 && push_words && push_word_count > 0) {
            vkCmdPushConstants(
                cmd_buf, pipe.pipe_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                0, static_cast<uint32_t>(push_word_count * sizeof(uint32_t)), push_words);
        }
        vkCmdDispatch(cmd_buf, gx, gy, gz);
        ++pending_dispatches;
        return true;
    }

    float submit_and_wait_ms() {
        if (!ready || !cmd_recording) return 0.0f;
        vkEndCommandBuffer(cmd_buf);
        cmd_recording = false;

        vkResetFences(device, 1, &fence);
        const auto t0 = std::chrono::steady_clock::now();
        VkSubmitInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
        si.commandBufferCount = 1;
        si.pCommandBuffers = &cmd_buf;
        if (vkQueueSubmit(compute_queue, 1, &si, fence) == VK_SUCCESS) {
            vkWaitForFences(device, 1, &fence, VK_TRUE, UINT64_MAX);
        }
        const auto t1 = std::chrono::steady_clock::now();
        vkResetDescriptorPool(device, desc_pool, 0);
        pending_dispatches = 0;
        return std::chrono::duration<float, std::milli>(t1 - t0).count();
    }
};

CCC_REGISTER_PLUGIN(VkContextService)
