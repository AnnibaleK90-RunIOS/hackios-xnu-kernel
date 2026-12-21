/* Persistent buffers shared by the GPU, GMU and the host during bring-up. */
#ifndef _DEV_ADRENO8_MEMORY_PRIVATE_H
#define _DEV_ADRENO8_MEMORY_PRIVATE_H
#include "adreno8_private.h"

#define ADRENO8_MEM_READ  1u
#define ADRENO8_MEM_WRITE 2u
#define ADRENO8_MEM_EXEC  4u
#define ADRENO8_MEM_PRIV  8u

/* The kernel's own GPU memory (struct adreno8_memory, 32-bit addresses in its fields and in HFI). */
#define ADRENO8_GPU_IOVA_START 0x10000000u
#define ADRENO8_GPU_IOVA_END   0xe0000000u

/* External BOs (adreno8_bo_reserve) are placed only here: 12 GiB above the 32-bit range, inside
 * the 39-bit TTBR0 range. struct adreno8_gpu_space has a table slot for every 2 MB below the end. */
#define ADRENO8_GPU_BO_START   0x100000000ULL
#define ADRENO8_GPU_BO_END     0x400000000ULL

/* kgsl_iommu.h at d50b305f7da9: KGSL_IOMMU_SECURE_BASE32 starts the 32-bit secure
 * subset of the SECVID trusted range. The allocator's uint32_t exclusive
 * end leaves the final 4 KiB page unused. */
#define ADRENO8_SECURE_IOVA_START 0xf0000000u
#define ADRENO8_SECURE_IOVA_END   0xfffff000u

struct adreno8_memory {
	const char *name;
	vm_offset_t memory;
	uint32_t size, gpu_address, gmu_address;
};

/* Calls are serialized by the boot/HFI caller. Published mappings last until reset. */
extern struct adreno8_gpu_space adreno8_gpu_space;
bool adreno8_space_find_range(struct adreno8_gpu_space *, uint64_t start, uint64_t end,
    uint64_t size, uint64_t alignment, uint64_t *address);
bool adreno8_space_map_region(struct adreno8_gpu_space *, uint32_t address,
    vm_offset_t memory, uint32_t size, uint32_t prot);
/* Check an active non-secure space without changing registers or issuing ATOS. */
bool adreno8_space_check(struct adreno8_gpu_space *, uint32_t stream, uint32_t match);
struct adreno8_memory *adreno8_gpu_alloc(const char *name, uint32_t size,
    uint32_t alignment, uint32_t prot);
struct adreno8_memory *adreno8_gmu_alloc(const char *name, uint32_t size,
    uint32_t alignment, uint32_t prot);
bool adreno8_gpu_memory_enable(void);
/* Read back the existing CB0 configuration. Failure closes allocation admission. */
bool adreno8_gpu_memory_verify(void);
bool adreno8_gpu_memory_ready(void);
bool adreno8_gpu_faulted(void);
bool adreno8_gpu_software_failed(void);
uint32_t adreno8_gpu_hardware_faults(void);
bool adreno8_memory_retained(void);
void adreno8_memory_set_recover_armed(bool armed);
bool adreno8_memory_reset_for_recovery(void);
/* CPU writes require publish before device access. Acquire requires clean CPU lines;
 * the CPU and device must not write the same cache line concurrently. */
bool adreno8_memory_publish(const struct adreno8_memory *, uint32_t offset, uint32_t size);
bool adreno8_memory_acquire(const struct adreno8_memory *, uint32_t offset, uint32_t size);

#endif
