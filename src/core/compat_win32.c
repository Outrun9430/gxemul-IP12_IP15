/*
 *  Copyright (C) 2003-2021  Anders Gavare.  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *  3. The name of the author may not be used to endorse or promote products
 *     derived from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 *  ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 *  OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 *  HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 *  OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 *  SUCH DAMAGE.
 *
 *
 *
 *
 *  What GXemul needs from POSIX and BSD, on Windows (mingw-w64).  See
 *  src/include/compat_win32.h.
 */

#ifdef _WIN32

#define	WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <iphlpapi.h>
#include <commdlg.h>
#include <shlobj.h>

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "compat_win32.h"
#include "sockets.h"
#include "devices.h"


/*
 *  random(), srandom():
 *
 *  Windows' rand() only gives 15 bits, and random() should give 31.  This
 *  is a 64-bit xorshift generator, which is good enough for the emulator.
 */
static uint64_t random_state = 0x2545f4914f6cdd1dULL;

long random(void)
{
	random_state ^= random_state << 13;
	random_state ^= random_state >> 7;
	random_state ^= random_state << 17;

	return (long) (random_state >> 33);
}

void srandom(unsigned int seed)
{
	random_state = 0x2545f4914f6cdd1dULL ^ seed;
	if (random_state == 0)
		random_state = 1;
}


/*
 *  mmap(), munmap():
 *
 *  Only anonymous memory, which the emulator uses for RAM and page tables.
 *  VirtualAlloc() memory is zero-filled, and pages only become real when
 *  they are first used, as with mmap().
 */
void *mmap(void *addr, size_t len, int prot, int flags, int fd, off_t offset)
{
	void *p;

	if (!(flags & MAP_ANON) || fd != -1)
		return MAP_FAILED;

	p = VirtualAlloc(NULL, len, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
	return p != NULL ? p : MAP_FAILED;
}

int munmap(void *addr, size_t len)
{
	return VirtualFree(addr, 0, MEM_RELEASE) ? 0 : -1;
}


/*
 *  win32_timer_*():
 *
 *  The timer framework (src/core/timer.c) uses these instead of SIGALRM
 *  and setitimer().  The tick function runs on a thread pool thread, so
 *  timer.c takes the lock when it changes its list of timers.
 */
static SRWLOCK timer_lock = SRWLOCK_INIT;
static HANDLE timer_handle = NULL;
static void (*timer_tick_function)(void);

static VOID CALLBACK win32_timer_callback(PVOID param, BOOLEAN fired)
{
	win32_timer_lock();
	timer_tick_function();
	win32_timer_unlock();
}

void win32_timer_start(void (*tick)(void), double hz)
{
	DWORD ms = (DWORD) (1000.0 / hz);

	if (ms < 1)
		ms = 1;

	timer_tick_function = tick;
	CreateTimerQueueTimer(&timer_handle, NULL, win32_timer_callback,
	    NULL, ms, ms, WT_EXECUTEDEFAULT);
}

void win32_timer_stop(void)
{
	if (timer_handle == NULL)
		return;

	/*  Waits for a running tick to finish:  */
	DeleteTimerQueueTimer(NULL, timer_handle, INVALID_HANDLE_VALUE);
	timer_handle = NULL;
}

void win32_timer_lock(void)
{
	AcquireSRWLockExclusive(&timer_lock);
}

void win32_timer_unlock(void)
{
	ReleaseSRWLockExclusive(&timer_lock);
}


/*
 *  win32_console_*(), win32_stdin_*(), win32_set_ctrl_c_handler():
 *
 *  The console is put in raw mode (no line editing or echo), with VT input
 *  (so arrow keys etc. arrive as escape sequences, as in a Unix terminal)
 *  and VT output (for the guest's escape sequences).
 *
 *  select() only works with sockets on Windows, so a thread reads the
 *  console's key presses into a buffer.  Ctrl-C arrives as a character
 *  (as ENABLE_PROCESSED_INPUT is off), and the thread calls the Ctrl-C
 *  handler for it, as SIGINT would on Unix.  Ctrl-Break, and Ctrl-C when
 *  stdin isn't a console, come through SetConsoleCtrlHandler().
 *
 *  When stdin isn't a console (a pipe or a file), it is read as such.
 */
#define	STDIN_BUF_LEN	4096

static HANDLE stdin_handle;
static int stdin_is_console;
static DWORD old_stdin_mode, old_stdout_mode;
static int console_modes_saved;
static void (*ctrl_c_handler)(int);

static SRWLOCK stdin_lock = SRWLOCK_INIT;
static unsigned char stdin_buf[STDIN_BUF_LEN];
static int stdin_head, stdin_tail;
static HANDLE stdin_thread;

static DWORD WINAPI stdin_thread_main(LPVOID param)
{
	INPUT_RECORD r;
	DWORD n;

	for (;;) {
		int repeat;
		unsigned char ch;

		if (!ReadConsoleInputA(stdin_handle, &r, 1, &n)) {
			Sleep(100);
			continue;
		}

		if (n == 0 || r.EventType != KEY_EVENT ||
		    !r.Event.KeyEvent.bKeyDown ||
		    r.Event.KeyEvent.uChar.AsciiChar == 0)
			continue;

		ch = r.Event.KeyEvent.uChar.AsciiChar;
		repeat = r.Event.KeyEvent.wRepeatCount;

		if (ch == 3) {
			if (ctrl_c_handler != NULL)
				ctrl_c_handler(SIGINT);
			continue;
		}

		AcquireSRWLockExclusive(&stdin_lock);
		while (repeat-- > 0 &&
		    (stdin_head + 1) % STDIN_BUF_LEN != stdin_tail) {
			stdin_buf[stdin_head] = ch;
			stdin_head = (stdin_head + 1) % STDIN_BUF_LEN;
		}
		ReleaseSRWLockExclusive(&stdin_lock);
	}

	return 0;
}

void win32_console_init(void)
{
	HANDLE out = GetStdHandle(STD_OUTPUT_HANDLE);
	DWORD mode;

	stdin_handle = GetStdHandle(STD_INPUT_HANDLE);
	stdin_is_console = GetConsoleMode(stdin_handle, &old_stdin_mode);

	if (stdin_is_console) {
		mode = old_stdin_mode;
		mode &= ~(ENABLE_LINE_INPUT | ENABLE_ECHO_INPUT |
		    ENABLE_PROCESSED_INPUT);
		mode |= ENABLE_VIRTUAL_TERMINAL_INPUT;
		SetConsoleMode(stdin_handle, mode);

		if (stdin_thread == NULL)
			stdin_thread = CreateThread(NULL, 0,
			    stdin_thread_main, NULL, 0, NULL);
	}

	if (GetConsoleMode(out, &old_stdout_mode))
		SetConsoleMode(out, old_stdout_mode |
		    ENABLE_VIRTUAL_TERMINAL_PROCESSING);

	console_modes_saved = 1;
}

void win32_console_restore(void)
{
	if (!console_modes_saved)
		return;

	if (stdin_is_console)
		SetConsoleMode(stdin_handle, old_stdin_mode);
	SetConsoleMode(GetStdHandle(STD_OUTPUT_HANDLE), old_stdout_mode);
	console_modes_saved = 0;
}

int win32_stdin_avail(void)
{
	DWORD avail;
	int res;

	if (stdin_handle == NULL)
		stdin_handle = GetStdHandle(STD_INPUT_HANDLE);

	if (!stdin_is_console) {
		if (GetFileType(stdin_handle) == FILE_TYPE_PIPE)
			return !PeekNamedPipe(stdin_handle, NULL, 0, NULL,
			    &avail, NULL) || avail > 0;
		return 1;
	}

	AcquireSRWLockShared(&stdin_lock);
	res = stdin_head != stdin_tail;
	ReleaseSRWLockShared(&stdin_lock);
	return res;
}

int win32_stdin_read(unsigned char *buf, int len)
{
	DWORD n;
	int got = 0;

	if (!stdin_is_console) {
		if (!ReadFile(stdin_handle, buf, len, &n, NULL))
			return -1;
		return n;
	}

	AcquireSRWLockExclusive(&stdin_lock);
	while (got < len && stdin_tail != stdin_head) {
		buf[got++] = stdin_buf[stdin_tail];
		stdin_tail = (stdin_tail + 1) % STDIN_BUF_LEN;
	}
	ReleaseSRWLockExclusive(&stdin_lock);

	return got;
}

static BOOL WINAPI win32_ctrl_handler(DWORD type)
{
	if (type != CTRL_C_EVENT && type != CTRL_BREAK_EVENT) {
		dev_mc146818_save_nvram();
		return FALSE;
	}

	ctrl_c_handler(SIGINT);
	return TRUE;
}

void win32_set_ctrl_c_handler(void (*handler)(int))
{
	if (ctrl_c_handler == NULL)
		SetConsoleCtrlHandler(win32_ctrl_handler, TRUE);
	ctrl_c_handler = handler;
}


/*
 *  win32_sockets_init():
 */
void win32_sockets_init(void)
{
	WSADATA wsadata;

	if (WSAStartup(MAKEWORD(2, 2), &wsadata) != 0) {
		fprintf(stderr, "Could not start Winsock\n");
		exit(1);
	}
}

/*
 *  win32_nameserver():
 *
 *  Windows has no /etc/resolv.conf; GetNetworkParams() knows the DNS
 *  servers instead.
 */
const char *win32_nameserver(void)
{
	static char addr[16];
	ULONG len = 0;
	FIXED_INFO *info;

	if (GetNetworkParams(NULL, &len) != ERROR_BUFFER_OVERFLOW)
		return NULL;

	info = (FIXED_INFO *) malloc(len);
	if (info == NULL)
		return NULL;

	if (GetNetworkParams(info, &len) != NO_ERROR ||
	    info->DnsServerList.IpAddress.String[0] == '\0') {
		free(info);
		return NULL;
	}

	snprintf(addr, sizeof(addr), "%s",
	    info->DnsServerList.IpAddress.String);
	free(info);
	return addr;
}

/*
 *  win32_replace_file():
 *
 *  Renames a file, replacing the file that has the new name (if any),
 *  which Windows' rename() doesn't do.  Sets errno on failure.
 */
bool win32_replace_file(const char *from, const char *to)
{
	if (MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING |
	    MOVEFILE_WRITE_THROUGH))
		return true;
	errno = GetLastError() == ERROR_ACCESS_DENIED ? EACCES : EIO;
	return false;
}


/*
 *  win32_exe_dir():
 *
 *  Returns the directory this executable is in (the caller frees it), or
 *  NULL if it isn't known.
 */
char *win32_exe_dir(void)
{
	char exe[MAX_PATH], *p;

	if (GetModuleFileNameA(NULL, exe, sizeof(exe)) == 0)
		return NULL;
	if ((p = strrchr(exe, '\\')) == NULL)
		return NULL;
	*p = '\0';
	return strdup(exe);
}


/*
 *  Listening sockets (see sockets.h):
 */

#define	MAX_LISTENERS	64
static int listeners[MAX_LISTENERS];
static int n_listeners;

int socket_bind_listener(int s, const struct sockaddr *addr, int len,
	int wait)
{
	int tries = wait? 30 : 1, e;

	for (;;) {
		if (bind(s, addr, len) == 0)
			return 0;
		e = WSAGetLastError();
		if (!socket_in_use(e) || --tries <= 0)
			break;
		Sleep(100);
	}
	WSASetLastError(e);
	return -1;
}

void socket_listener_add(int s)
{
	if (n_listeners < MAX_LISTENERS)
		listeners[n_listeners ++] = s;
	else
		fprintf(stderr, "gxemul: more than %i listening sockets; a "
		    "reset may not get the same ports\n", MAX_LISTENERS);
}

void socket_listener_remove(int s)
{
	for (int i = 0; i < n_listeners; i++)
		if (listeners[i] == s) {
			listeners[i] = listeners[-- n_listeners];
			return;
		}
}

void socket_listeners_close(void)
{
	while (n_listeners > 0)
		closesocket(listeners[-- n_listeners]);
}


/*
 *  win32_spawn_self():
 *
 *  Starts another gxemul (this executable) with the arguments given (a
 *  NULL-terminated list, without the program name), without waiting for
 *  it.  With detached, it has no console; otherwise it uses this one.
 */
bool win32_spawn_self(const char *const *args, bool detached)
{
	char exe[MAX_PATH], cmd[8192];
	STARTUPINFOA si;
	PROCESS_INFORMATION pi;
	size_t n;

	if (GetModuleFileNameA(NULL, exe, sizeof(exe)) == 0)
		return false;
	snprintf(cmd, sizeof(cmd), "\"%s\"", exe);
	for (; *args != NULL; args++) {
		n = strlen(cmd);
		snprintf(cmd + n, sizeof(cmd) - n, " \"%s\"", *args);
	}

	memset(&si, 0, sizeof(si));
	si.cb = sizeof(si);
	if (!CreateProcessA(exe, cmd, NULL, NULL, FALSE, detached ?
	    DETACHED_PROCESS : 0, NULL, NULL, &si, &pi))
		return false;
	CloseHandle(pi.hThread);
	CloseHandle(pi.hProcess);
	return true;
}


/*
 *  The file chooser:  GetOpenFileName() is modal, so it runs in a thread
 *  of its own, which sets chooser_finished when it returns.
 */

static HANDLE chooser_thread;
static volatile LONG chooser_finished;
static char chooser_title[256];
static char chooser_start[MAX_PATH];
static char chooser_path[MAX_PATH];
static bool chooser_save;
static bool chooser_folder;
static BOOL chooser_ok;

/*  Starts the folder chooser in chooser_start:  */
static int CALLBACK folder_callback(HWND hwnd, UINT msg, LPARAM lparam,
	LPARAM data)
{
	(void) lparam;
	if (msg == BFFM_INITIALIZED && chooser_start[0] != '\0')
		SendMessageA(hwnd, BFFM_SETSELECTIONA, TRUE, data);
	return 0;
}

static BOOL choose_folder(void)
{
	BROWSEINFOA bi;
	LPITEMIDLIST pidl;
	BOOL ok = FALSE;

	/*  (The "new" dialog, with Make New Folder, needs OLE.)  */
	OleInitialize(NULL);
	memset(&bi, 0, sizeof(bi));
	bi.lpszTitle = chooser_title;
	bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
	bi.lpfn = folder_callback;
	bi.lParam = (LPARAM) chooser_start;
	pidl = SHBrowseForFolderA(&bi);
	if (pidl != NULL) {
		ok = SHGetPathFromIDListA(pidl, chooser_path);
		CoTaskMemFree(pidl);
	}
	OleUninitialize();
	return ok;
}

static DWORD WINAPI chooser_thread_main(LPVOID param)
{
	OPENFILENAMEA ofn;

	if (chooser_folder) {
		chooser_ok = choose_folder();
		InterlockedExchange(&chooser_finished, 1);
		return 0;
	}

	memset(&ofn, 0, sizeof(ofn));
	ofn.lStructSize = sizeof(ofn);
	ofn.lpstrFilter = "All files\0*.*\0";
	ofn.lpstrFile = chooser_path;
	ofn.nMaxFile = sizeof(chooser_path);
	ofn.lpstrInitialDir = chooser_start[0] != '\0' ? chooser_start : NULL;
	ofn.lpstrTitle = chooser_title;

	/*  (Without OFN_NOCHANGEDIR, the current directory would change.)  */
	ofn.Flags = OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR | OFN_HIDEREADONLY |
	    OFN_EXPLORER;

	if (chooser_save) {
		ofn.Flags |= OFN_OVERWRITEPROMPT;
		chooser_ok = GetSaveFileNameA(&ofn);
	} else {
		ofn.Flags |= OFN_FILEMUSTEXIST;
		chooser_ok = GetOpenFileNameA(&ofn);
	}
	InterlockedExchange(&chooser_finished, 1);
	return 0;
}

bool win32_choose_file(const char *title, const char *start_dir, bool save,
	const char *default_name, bool folder)
{
	if (chooser_thread != NULL)
		return false;

	snprintf(chooser_title, sizeof(chooser_title), "%s", title);
	snprintf(chooser_start, sizeof(chooser_start), "%s",
	    start_dir != NULL ? start_dir : "");
	for (char *p = chooser_start; *p != '\0'; p++)
		if (*p == '/')
			*p = '\\';
	snprintf(chooser_path, sizeof(chooser_path), "%s",
	    default_name != NULL ? default_name : "");
	chooser_save = save;
	chooser_folder = folder;
	chooser_finished = 0;

	chooser_thread = CreateThread(NULL, 0, chooser_thread_main, NULL, 0,
	    NULL);
	return chooser_thread != NULL;
}

bool win32_choose_file_done(char **path)
{
	if (chooser_thread == NULL || !chooser_finished)
		return false;

	WaitForSingleObject(chooser_thread, INFINITE);
	CloseHandle(chooser_thread);
	chooser_thread = NULL;

	*path = chooser_ok ? strdup(chooser_path) : NULL;
	return true;
}

#endif	/*  _WIN32  */
