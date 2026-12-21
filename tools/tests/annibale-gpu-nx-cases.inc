static void host_memory_import() {
    /* 0x7c works without gpu_coherent: one import flush, read-only skipped later, idle tracked skipped, writable named flushed */
    for (bool readonly : {false, true}) for (bool coherent : {false, true}) {
        reset(); auto c = client(); gGPUCoherent = coherent; gGPUCached = coherent;
        protect_inout = readonly;
        annibale_memory req{}; req.address = 0x200000; req.size = 2 * PAGE_SIZE; struct gpu_io_stat io{};
        assert(c.memoryBuffer(&req, &io) == kIOReturnSuccess);
        auto *b = &c.fBuffers[req.handle - 1];
        assert((b->flags & GPU_BUFFER_HOST) != 0 && b->size == 2 * PAGE_SIZE && !b->pooled);
        assert(((b->flags & MSM_BO_GPU_READONLY) != 0) == readonly);
        assert(flush_calls == 1 && last_flush_size == 2 * PAGE_SIZE && flushed_bytes == 2 * PAGE_SIZE);
        msm_gem_info gi{}; gi.handle = req.handle; gi.info = MSM_INFO_GET_FLAGS;
        assert(c.gemInfo(&gi) == kIOReturnSuccess && (gi.value & GPU_BUFFER_HOST) == 0);
        assert(((gi.value & MSM_BO_GPU_READONLY) != 0) == readonly);

        msm_gem_submit_bo bos[1] = {{0, req.handle, 0}}; msm_gem_submit_cmd cmd{};
        cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
        msm_gem_submit sreq{}; sreq.nr_cmds = sreq.nr_bos = 1;
        sreq.bos = reinterpret_cast<uint64_t>(bos); sreq.cmds = reinterpret_cast<uint64_t>(&cmd);
        flushed_bytes = 0; flush_calls = 0;
        assert(c.submit(&sreq, &io) == kIOReturnSuccess);
        bool wrote = !coherent && !readonly;
        assert(flushed_bytes == (wrote ? 2 * PAGE_SIZE : 0));
        assert(wrote ? gGPUStat.host_rw_flushed == 2 * PAGE_SIZE : gGPUStat.host_ro_skipped == (readonly && !coherent ? 2 * PAGE_SIZE : 0));
        flushed_bytes = 0; flush_calls = 0; bos[0].flags = GPU_SUBMIT_BO_TRACK;
        assert(c.submit(&sreq, &io) == kIOReturnSuccess);
        assert(flushed_bytes == 0 && (!coherent ? gGPUStat.host_track_skipped == 2 * PAGE_SIZE : gGPUStat.host_track_skipped == 0));
        bos[0].flags = 0; fence_done = true; c.freeBuffer(b);
        assert(c.fBufferCount == 0); c.free();
    }
}
static void surface_mapped_and_track() {
    reset(); auto c = client();
    const uint64_t alloc = PAGE_SIZE; const uint32_t row = 64;
    const uint64_t mapped = round_page_64(alloc + 4ull * row) + PAGE_SIZE;
    auto *root = new IOBufferMemoryDescriptor(PAGE_SIZE + mapped);
    MiniIOSurface s{}; s.memory = root; s.kbase = root->bytes; s.kpixels = root->bytes + PAGE_SIZE;
    s.info.allocSize = alloc; s.info.bytesPerRow = row; surface_lookup = &s;
    annibale_surface req{}; struct gpu_io_stat io{};
    assert(c.surfaceBuffer(&req, &io) == kIOReturnSuccess);
    auto *b = &c.fBuffers[req.handle - 1];
    assert(req.size == mapped && b->size == mapped && b->memory->getLength() == mapped);
    assert(map_calls == mapped / 4096);
    msm_gem_submit_bo bos[1] = {{GPU_SUBMIT_BO_TRACK, req.handle, 0}}; msm_gem_submit_cmd cmd{};
    cmd.type = MSM_SUBMIT_CMD_BUF; cmd.size = 4;
    msm_gem_submit sreq{}; sreq.nr_cmds = sreq.nr_bos = 1;
    sreq.bos = reinterpret_cast<uint64_t>(bos); sreq.cmds = reinterpret_cast<uint64_t>(&cmd);
    flushed_bytes = 0; assert(c.submit(&sreq, &io) == kIOReturnSuccess);
    assert(flushed_bytes == 0 && s.drawn == 17 && b->fence == 17);
    fence_done = true; c.freeBuffer(b); MiniIOSurfaceDrop(&s); assert(root->freed); c.free();
}
