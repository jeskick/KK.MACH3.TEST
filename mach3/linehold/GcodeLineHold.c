#define WIN32_LEAN_AND_MEAN
#include <windows.h>

/* Mach3 R3.043.066, image base 0x400000, no ASLR.
   The G-code window follows 0x6834dc. Code() copies engine+0x11bb10 into that
   line, and a macro leaves engine+0x11bb10 at 0, so the window jumps to the
   start of the file. Writing OEM DRO 816 does not change either value. */

static volatile LONG g_line = 0;
static volatile LONG g_phase = 0; /* 1 = M6Start and the pause, 2 = M6End */
static volatile LONG g_seen_wait = 0;
static volatile DWORD g_wait_cleared_at = 0;
static volatile DWORD g_script_idle_at = 0;
static HANDLE g_thread = NULL;
static HINSTANCE g_inst = NULL;
static LONG g_pinned = 0;

static int mach3_ok(void)
{
    const unsigned char *code;
    if ((DWORD)(DWORD_PTR)GetModuleHandleA(NULL) != 0x400000)
        return 0;
    code = (const unsigned char *)0x47f66d;
    return code[0] == 0x8B && code[1] == 0x80 && code[2] == 0x10 &&
           code[3] == 0xBB && code[4] == 0x11 && code[5] == 0x00;
}

static DWORD engine_ptr(void)
{
    if (!mach3_ok())
        return 0;
    return *(volatile DWORD *)0x68385c;
}

static int wait_flag(void)
{
    DWORD engine = engine_ptr();
    if (!engine)
        return 0;
    return *(volatile unsigned char *)(engine + 0xc3630) != 0;
}

static LONG script_count(void)
{
    DWORD engine = engine_ptr();
    if (!engine)
        return 0;
    return *(volatile LONG *)(engine + 0x11cd0c);
}

static void apply_line(LONG line)
{
    DWORD engine;
    if (line <= 0 || !mach3_ok())
        return;
    *(volatile DWORD *)0x6834dc = (DWORD)line;
    *(volatile DWORD *)0x6834e0 = (DWORD)line;
    engine = engine_ptr();
    if (engine)
        *(volatile DWORD *)(engine + 0x11bb10) = (DWORD)line;
}

static void clear_hold(void)
{
    g_phase = 0;
    g_line = 0;
    g_seen_wait = 0;
    g_wait_cleared_at = 0;
    g_script_idle_at = 0;
}

static DWORD WINAPI worker(LPVOID unused)
{
    (void)unused;
    for (;;) {
        LONG phase = g_phase;
        LONG line = g_line;
        DWORD now;
        if (phase == 0 || line <= 0) {
            Sleep(20);
            continue;
        }
        now = GetTickCount();
        if (wait_flag())
            g_seen_wait = 1;
        if (phase == 1 && g_seen_wait && !wait_flag()) {
            if (g_wait_cleared_at == 0)
                g_wait_cleared_at = now;
            if (now - g_wait_cleared_at > 3000) {
                clear_hold();
                continue;
            }
        } else if (phase == 1) {
            g_wait_cleared_at = 0;
        }
        if (phase == 2) {
            if (script_count() > 0) {
                g_script_idle_at = 0;
            } else {
                if (g_script_idle_at == 0)
                    g_script_idle_at = now;
                if (now - g_script_idle_at > 2000) {
                    clear_hold();
                    continue;
                }
            }
        }
        apply_line(line);
        Sleep(10);
    }
    return 0;
}

/* Mach3 unloads a macro DLL when the script returns. The hold thread must
   outlive M6Start, so pin this module before the thread starts. */
static int pin_module(void)
{
    char path[MAX_PATH];
    if (g_pinned)
        return 1;
    if (!g_inst)
        return 0;
    if (!GetModuleFileNameA(g_inst, path, MAX_PATH))
        return 0;
    if (!LoadLibraryA(path))
        return 0;
    g_pinned = 1;
    return 1;
}

static void ensure_thread(void)
{
    if (!pin_module())
        return;
    if (!g_thread)
        g_thread = CreateThread(NULL, 0, worker, NULL, 0, NULL);
}

__declspec(dllexport) LONG __stdcall HoldGcodeLine(LONG line)
{
    if (!mach3_ok())
        return 0;
    ensure_thread();
    if (line <= 0) {
        if (g_phase != 0 && g_line > 0)
            line = g_line;
        else {
            line = (LONG)*(volatile DWORD *)0x6834dc;
            if (line <= 0)
                line = (LONG)*(volatile DWORD *)0x6834e0;
        }
    }
    if (line <= 0)
        return 0;
    g_line = line;
    if (g_seen_wait && !wait_flag())
        g_phase = 2;
    else if (g_phase == 0)
        g_phase = 1;
    g_wait_cleared_at = 0;
    g_script_idle_at = 0;
    apply_line(line);
    return line;
}

__declspec(dllexport) LONG __stdcall ReleaseGcodeLine(void)
{
    clear_hold();
    return 1;
}

BOOL WINAPI DllMain(HINSTANCE inst, DWORD reason, LPVOID reserved)
{
    (void)reserved;
    if (reason == DLL_PROCESS_ATTACH) {
        g_inst = inst;
        DisableThreadLibraryCalls(inst);
    }
    return TRUE;
}
