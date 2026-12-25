#ifndef	SOCKETS_H
#define	SOCKETS_H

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
 *  Sockets, with BSD sockets or Winsock 2 (on Windows).  Winsock has the
 *  same functions, except for closing, non-blocking mode and error codes,
 *  which are used through the definitions here.
 */

#ifdef _WIN32

#include <winsock2.h>
#include <ws2tcpip.h>

#define	socket_close(s)		closesocket(s)
#define	socket_error()		WSAGetLastError()
#define	SHUT_WR			SD_SEND
#define	socket_clear_error()	WSASetLastError(0)

#define	SOCKET_EWOULDBLOCK	WSAEWOULDBLOCK
#define	SOCKET_EINTR		WSAEINTR
#define	SOCKET_EADDRINUSE	WSAEADDRINUSE

/*  A bind() to a port that is taken (WSAEACCES: held by a socket that
    excludes others, or in a range that Windows reserves):  */
#define	socket_in_use(e)	((e) == WSAEADDRINUSE || (e) == WSAEACCES)

/*  A non-blocking connect() which hasn't finished yet:  */
#define	socket_connect_pending(e)	\
	((e) == WSAEWOULDBLOCK || (e) == WSAEINPROGRESS)

static inline int socket_set_nonblocking(int s)
{
	u_long one = 1;
	return ioctlsocket(s, FIONBIO, &one);
}

/*  (A reset spawns a new process, which doesn't inherit sockets.)  */
static inline int socket_set_cloexec(int s)
{
	(void) s;
	return 0;
}

#else

#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>

#define	socket_close(s)		close(s)
#define	socket_error()		errno
#define	socket_clear_error()	(errno = 0)

#define	SOCKET_EWOULDBLOCK	EWOULDBLOCK
#define	SOCKET_EINTR		EINTR
#define	SOCKET_EADDRINUSE	EADDRINUSE

#define	socket_in_use(e)	((e) == EADDRINUSE)

/*  A non-blocking connect() which hasn't finished yet:  */
#define	socket_connect_pending(e)	((e) == EINPROGRESS || (e) == EINTR)

static inline int socket_set_nonblocking(int s)
{
	return fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
}

/*  Closed on exec, so that a reset (which execs gxemul again) can bind
    the same ports and open the same devices again:  */
static inline int socket_set_cloexec(int s)
{
	return fcntl(s, F_SETFD, fcntl(s, F_GETFD) | FD_CLOEXEC);
}

/*  (See below.)  SO_REUSEADDR lets a port whose connections are in
    TIME_WAIT be used again at once, and a reset execs gxemul again, which
    closes the listening sockets first.  */
static inline int socket_bind_listener(int s, const struct sockaddr *addr,
	int len, int wait)
{
	int one = 1;
	(void) wait;
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (void *) &one, sizeof(one));
	return bind(s, addr, len);
}
static inline void socket_listener_add(int s)	{ (void) s; }
static inline void socket_listener_remove(int s)	{ (void) s; }
static inline void socket_listeners_close(void)	{ }

/*  (See below.)  A plain bind(), for a socket that isn't a TCP listener:  */
static inline int socket_bind_wait(int s, const struct sockaddr *addr,
	int len)
{
	return bind(s, addr, len);
}

#endif

#ifdef _WIN32
/*
 *  Listening sockets.  socket_bind_listener() binds a socket that is to
 *  listen, and returns as bind() does.  On Windows it doesn't set
 *  SO_REUSEADDR: there, that lets a second socket listen on a port another
 *  one listens on, without an error, and connections go to the first.
 *  (Without it, a port whose connections are in TIME_WAIT can still be
 *  used again at once.)  With wait, a port that is in use is tried again
 *  for up to 3 seconds, for a gxemul that is still exiting.
 *
 *  socket_listener_add() notes a listening socket (or another one bound
 *  to a fixed port), socket_listener_remove() forgets one that is closed,
 *  and socket_listeners_close() closes them all: a reset starts gxemul
 *  again while this one still runs, and the new one must get the same
 *  ports.  socket_bind_wait() binds any other socket, waiting as above.
 */
int socket_bind_listener(int s, const struct sockaddr *addr, int len,
	int wait);
void socket_listener_add(int s);
void socket_listener_remove(int s);
void socket_listeners_close(void);
#define	socket_bind_wait(s, addr, len)	socket_bind_listener(s, addr, len, 1)
#endif

/*  EAGAIN and EWOULDBLOCK may differ:  */
#ifdef EAGAIN
#define	socket_would_block(e)	((e) == SOCKET_EWOULDBLOCK || (e) == EAGAIN)
#else
#define	socket_would_block(e)	((e) == SOCKET_EWOULDBLOCK)
#endif

#endif	/*  SOCKETS_H  */
