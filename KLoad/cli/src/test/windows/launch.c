// Windows can't start a shell script the way it starts adb.exe. A copy of this next to x.sh, named x.exe,
// runs x.sh with the arguments exactly as they came. Built by check.sh, on Windows only.
#include <windows.h>
#include <stdio.h>
#include <wchar.h>

int wmain(void) {
    static wchar_t me[4096], cmd[32768];
    DWORD n = GetModuleFileNameW(NULL, me, 4096), code = 1;
    if (n < 5 || n >= 4096) return 1;
    me[n - 4] = 0; // Without .exe
    for (wchar_t *p = me; *p; p++) if (*p == L'\\') *p = L'/';
    // Everything after our own name, untouched.
    wchar_t *rest = GetCommandLineW();
    if (*rest == L'"') { rest = wcschr(rest + 1, L'"'); if (rest) rest++; }
    else rest = wcspbrk(rest, L" \t");
    swprintf(cmd, 32768, L"sh.exe \"%ls.sh\"%ls", me, rest ? rest : L"");
    SetEnvironmentVariableW(L"MSYS", L"noglob"); // Git Bash would expand a * in an argument.
    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    GetStartupInfoW(&si);
    if (!CreateProcessW(NULL, cmd, NULL, NULL, TRUE, 0, NULL, NULL, &si, &pi)) {
        fprintf(stderr, "launch: can't start sh.exe, error %lu\n", GetLastError());
        return 1;
    }
    WaitForSingleObject(pi.hProcess, INFINITE);
    GetExitCodeProcess(pi.hProcess, &code);
    return (int) code;
}
