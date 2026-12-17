/* Offline transport for the optional watch-manager profile.
 * One local Windows section; no listener, adapter or host network.
 * 0x0000 control/status, 0x1000 request, 0x80000 response.
 */
static void w120l_peer_init(MemoryRegion *sysmem)
{
#ifdef _WIN32
    if (getenv("W120L_OFFLINE_PEER")) {
        const unsigned len = 1 << 20;
        HANDLE h = CreateFileMappingW(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE,
                                      0, len, L"Local\\W120L-Offline-SPP-v1");
        if (!h || GetLastError() == ERROR_ALREADY_EXISTS) {
            error_report("W120L offline peer is already running or unavailable");
            exit(1);
        }
        void *p = MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, len);
        if (!p) {
            error_report("Unable to map W120L peer transport");
            exit(1);
        }
        /* Keep the handle open for the lifetime of the VM. */
        MemoryRegion *mr = g_new0(MemoryRegion, 1);
        memory_region_init_ram_ptr(mr, NULL, "w120l.offline-peer", len, p);
        memory_region_add_subregion_overlap(sysmem, 0xf9e00000, mr, 45);
    }
#endif
}
