/*
===========================================================================
Copyright (C) 2026 nobility contributors

This file is part of Quake III Arena source code.

Quake III Arena source code is free software; you can redistribute it
and/or modify it under the terms of the GNU General Public License as
published by the Free Software Foundation; either version 2 of the License,
or (at your option) any later version.

Quake III Arena source code is distributed in the hope that it will be
useful, but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with Quake III Arena source code; if not, write to the Free Software
Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
===========================================================================
*/
// sv_events.c -- machine-readable server events for a supervising process
//
// With sv_control set to the path of a Unix socket the supervisor listens
// on, the server connects to it at startup and writes a stream of
// MessagePack maps to it, one per event (MessagePack values are
// self-delimiting, so no framing is needed):
//
//   { type: "ready", map: "q3dm17" }
//   { type: "connect", slot: 0, addr: "127.0.0.1:51234" }
//   { type: "active", slot: 0 }
//   { type: "drop", slot: 0 }
//   { type: "scores", players: [{ slot, score, ping, name, addr }, ...] }
//   { type: "intermission", players: [...] }   (sorted best first)
//
// Strings are sent as MessagePack str; bytes outside printable ASCII (which
// Quake 3 allows in names) are replaced with '?' so they are valid UTF-8.
//
// Events go to their own connection rather than stdout because console
// output contains player-controlled text (names, chat) that could be made
// to look like an event. A socket the server connects to by path, rather
// than descriptors inherited from the supervisor, keeps descriptor numbers
// out of the contract: a supervisor runtime that recycles them carelessly
// (Bun, as of 1.3) can't cross-wire two servers.
//
// Everything is derived by comparing server state between frames, so the
// rest of the server only needs two calls: SV_EventsFrame and SV_EventsReady.
//
// With USE_WEBRTC, the same connection carries the other direction: the
// supervisor writes MessagePack maps to it to admit WebRTC players (see
// net_webrtc.h):
//
//   { type: "offer", peer: 7, sdp: "v=0..." }   a browser's offer
//   { type: "close", peer: 7 }                  drop that peer
//
// and the answers and peer state come back as events:
//
//   { type: "answer", peer: 7, sdp: "v=0..." }
//   { type: "peer", peer: 7, state: "open" | "closed" }

#include "server.h"
#include <msgpack.h>

#ifdef USE_WEBRTC
#include "../qcommon/net_webrtc.h"
#endif

#ifndef _WIN32
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/un.h>
#endif

static cvar_t	*sv_control;
static int		controlFd = -1;

typedef struct {
	clientState_t	state;
	char			addr[NET_ADDRSTRMAXLEN];
	int				score;
} eventSlot_t;

static eventSlot_t	lastSlots[MAX_CLIENTS];
static qboolean		lastIntermission;

static msgpack_sbuffer	eventBuf;
static msgpack_packer	eventPk;

// Whole events waiting for a pause in the supervisor's reading. Events are
// queued whole because a torn MessagePack value would desynchronise the
// stream, losing the supervisor's answers.
#define MAX_PENDING_EVENT_BYTES	(256 * 1024)

typedef struct pendingEvent_s {
	struct pendingEvent_s	*next;
	int						length;
	int						sent;
	byte					data[1];
} pendingEvent_t;

static pendingEvent_t	*eventHead, *eventTail;
static int				pendingBytes;

static void EV_PackStr( const char *s ) {
	char	clean[256];
	int		i;

	for ( i = 0; s[i] && i < (int)sizeof( clean ); i++ ) {
		unsigned char c = (unsigned char)s[i];
		clean[i] = ( c < 0x20 || c > 0x7e ) ? '?' : c;
	}
	msgpack_pack_str_with_body( &eventPk, clean, i );
}

static void EV_Key( const char *key ) {
	msgpack_pack_str_with_body( &eventPk, key, strlen( key ) );
}

/* Starts an event map with `fields` entries besides "type". */
static void EV_Begin( const char *type, int fields ) {
	msgpack_sbuffer_clear( &eventBuf );
	msgpack_pack_map( &eventPk, fields + 1 );
	EV_Key( "type" );
	EV_PackStr( type );
}

static void EV_Int( const char *key, int value ) {
	EV_Key( key );
	msgpack_pack_int( &eventPk, value );
}

static void EV_Str( const char *key, const char *value ) {
	EV_Key( key );
	EV_PackStr( value );
}

static void EV_Disable( const char *warning ) {
#ifndef _WIN32
	pendingEvent_t	*e, *next;

	Com_Printf( "WARNING: %s, events disabled\n", warning );
	close( controlFd );
	controlFd = -1;
	for ( e = eventHead ; e ; e = next ) {
		next = e->next;
		free( e );
	}
	eventHead = eventTail = NULL;
	pendingBytes = 0;
#endif
}

/* Sends queued events; back off when the socket can take no more. */
static void EV_Flush( void ) {
#ifndef _WIN32
	pendingEvent_t	*e;
	ssize_t			n;

	while ( eventHead ) {
		e = eventHead;
		n = write( controlFd, e->data + e->sent, e->length - e->sent );
		if ( n < 0 ) {
			if ( errno == EINTR ) {
				continue;
			}
			if ( errno == EAGAIN || errno == EWOULDBLOCK ) {
				return;
			}
			EV_Disable( "writing to sv_control failed" );
			return;
		}
		e->sent += n;
		pendingBytes -= n;
		if ( e->sent == e->length ) {
			eventHead = e->next;
			if ( !eventHead ) {
				eventTail = NULL;
			}
			free( e );
		}
	}
#endif
}

static void EV_End( void ) {
#ifndef _WIN32
	pendingEvent_t	*e;

	// A queue this long means a long stall, not a pause: like a broken
	// connection, there is no sign the supervisor still wants events.
	if ( pendingBytes + eventBuf.size > (size_t)MAX_PENDING_EVENT_BYTES ) {
		EV_Disable( "sv_control stopped reading" );
		return;
	}
	e = malloc( sizeof( *e ) + eventBuf.size );
	if ( !e ) {
		EV_Disable( "could not buffer an event" );
		return;
	}
	e->next = NULL;
	e->length = eventBuf.size;
	e->sent = 0;
	memcpy( e->data, eventBuf.data, eventBuf.size );
	pendingBytes += eventBuf.size;
	if ( eventTail ) {
		eventTail->next = e;
	} else {
		eventHead = e;
	}
	eventTail = e;

	EV_Flush();
#endif
}

static qboolean EV_Enabled( void ) {
	return controlFd >= 0;
}

static const char *EV_ClientAddr( client_t *cl ) {
	return NET_AdrToStringwPort( &cl->netchan.remoteAddress );
}

static int EV_ClientScore( int slot ) {
	return SV_GameClientNum( slot )->persistant[PERS_SCORE];
}

/* Packs "players": [...] for every active client, optionally sorted. */
static void EV_Players( qboolean sorted ) {
	int		order[MAX_CLIENTS];
	int		count = 0;
	int		i, j;
	client_t	*cl;

	for ( i = 0; i < sv_maxclients->integer; i++ ) {
		if ( svs.clients[i].state == CS_ACTIVE ) {
			order[count++] = i;
		}
	}
	if ( sorted ) {
		for ( i = 1; i < count; i++ ) {
			int slot = order[i];

			for ( j = i; j > 0 && EV_ClientScore( order[j - 1] ) < EV_ClientScore( slot ); j-- ) {
				order[j] = order[j - 1];
			}
			order[j] = slot;
		}
	}

	EV_Key( "players" );
	msgpack_pack_array( &eventPk, count );
	for ( i = 0; i < count; i++ ) {
		cl = &svs.clients[order[i]];
		msgpack_pack_map( &eventPk, 5 );
		EV_Int( "slot", order[i] );
		EV_Int( "score", EV_ClientScore( order[i] ) );
		EV_Int( "ping", cl->ping );
		EV_Str( "name", cl->name );
		EV_Str( "addr", EV_ClientAddr( cl ) );
	}
}

#ifdef USE_WEBRTC
static msgpack_unpacker	signalUnpacker;
static qboolean			signalsOpen;

#define MAX_SIGNAL_MESSAGE	65536

/* Looks up a key in a MessagePack map. */
static const msgpack_object *EV_MapGet( const msgpack_object *map, const char *key ) {
	uint32_t	i;
	size_t		len = strlen( key );

	if ( map->type != MSGPACK_OBJECT_MAP ) {
		return NULL;
	}
	for ( i = 0; i < map->via.map.size; i++ ) {
		const msgpack_object_kv *kv = &map->via.map.ptr[i];

		if ( kv->key.type == MSGPACK_OBJECT_STR && kv->key.via.str.size == len &&
			!memcmp( kv->key.via.str.ptr, key, len ) ) {
			return &kv->val;
		}
	}
	return NULL;
}

/* A closed channel cannot receive a disconnect message. Remove its game
 * entity and free its slot now, rather than keeping a zombie for UDP. */
static void SV_DropWebRTCPeer( unsigned peer ) {
	int i;

	if ( !svs.clients ) {
		return;
	}
	for ( i = 0; i < sv_maxclients->integer; i++ ) {
		client_t *cl = &svs.clients[i];

		if ( cl->state == CS_FREE || cl->netchan.remoteAddress.type != NA_WEBRTC ||
			NET_WebRTCPeer( cl->netchan.remoteAddress ) != peer ) {
			continue;
		}
		if ( cl->state >= CS_CONNECTED ) {
			SV_DropClient( cl, "connection closed" );
		}
		cl->state = CS_FREE;
	}
}

static void SV_HandleSignal( const msgpack_object *msg ) {
	const msgpack_object	*type = EV_MapGet( msg, "type" );
	const msgpack_object	*peer = EV_MapGet( msg, "peer" );
	const msgpack_object	*sdp = EV_MapGet( msg, "sdp" );
	char					sdpText[8192];

	if ( !type || type->type != MSGPACK_OBJECT_STR || !peer ||
		peer->type != MSGPACK_OBJECT_POSITIVE_INTEGER || peer->via.u64 > 0xffffffffu ) {
		Com_Printf( "WARNING: ignoring malformed signal\n" );
		return;
	}

	if ( type->via.str.size == 5 && !memcmp( type->via.str.ptr, "offer", 5 ) ) {
		if ( !sdp || sdp->type != MSGPACK_OBJECT_STR || sdp->via.str.size >= sizeof( sdpText ) ) {
			Com_Printf( "WARNING: ignoring offer without a usable sdp\n" );
			return;
		}
		memcpy( sdpText, sdp->via.str.ptr, sdp->via.str.size );
		sdpText[sdp->via.str.size] = 0;
		NET_WebRTC_Offer( (unsigned)peer->via.u64, sdpText );
	} else if ( type->via.str.size == 5 && !memcmp( type->via.str.ptr, "close", 5 ) ) {
		NET_WebRTC_ClosePeer( (unsigned)peer->via.u64 );
		SV_DropWebRTCPeer( (unsigned)peer->via.u64 );
	}
}

/* Reads whatever the supervisor has written; never blocks. */
static void SV_ReadSignals( void ) {
	msgpack_unpacked	result;
	msgpack_unpack_return	ret;
	ssize_t				n;

	if ( !signalsOpen ) {
		return;
	}

	for ( ;; ) {
		if ( !msgpack_unpacker_reserve_buffer( &signalUnpacker, 4096 ) ) {
			break;
		}
		// The socket is nonblocking: events queue up (EV_End), and reads
		// must not wait.
		n = recv( controlFd, msgpack_unpacker_buffer( &signalUnpacker ),
			msgpack_unpacker_buffer_capacity( &signalUnpacker ), MSG_DONTWAIT );
		if ( n > 0 ) {
			msgpack_unpacker_buffer_consumed( &signalUnpacker, n );
			continue;
		}
		if ( n == 0 || ( errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR ) ) {
			Com_Printf( "WARNING: sv_control closed, no more WebRTC players\n" );
			signalsOpen = qfalse;
		}
		break;
	}

	msgpack_unpacked_init( &result );
	while ( ( ret = msgpack_unpacker_next( &signalUnpacker, &result ) ) == MSGPACK_UNPACK_SUCCESS ) {
		SV_HandleSignal( &result.data );
	}
	msgpack_unpacked_destroy( &result );

	// A corrupt or absurdly large message cannot be resynchronised.
	if ( ret == MSGPACK_UNPACK_PARSE_ERROR || msgpack_unpacker_message_size( &signalUnpacker ) > MAX_SIGNAL_MESSAGE ) {
		Com_Printf( "WARNING: bad signal data on sv_control, no more WebRTC players\n" );
		signalsOpen = qfalse;
	}
}

static void SV_EmitSignals( void ) {
	static webrtcSignal_t	sig;

	while ( NET_WebRTC_PollSignal( &sig ) ) {
		if ( sig.type == WEBRTC_CLOSED ) {
			SV_DropWebRTCPeer( sig.peer );
		}
		if ( sig.type == WEBRTC_ANSWER ) {
			EV_Begin( "answer", 2 );
			EV_Int( "peer", (int)sig.peer );
			// SDP is CRLF-separated text from libdatachannel, so it is
			// packed as is rather than through EV_PackStr.
			EV_Key( "sdp" );
			msgpack_pack_str_with_body( &eventPk, sig.sdp, strlen( sig.sdp ) );
			EV_End();
		} else {
			EV_Begin( "peer", 2 );
			EV_Int( "peer", (int)sig.peer );
			EV_Str( "state", sig.type == WEBRTC_OPEN ? "open" : "closed" );
			EV_End();
		}
	}
}
#endif

/* Connects to the supervisor's socket; the server runs without events if it can't. */
static void SV_ControlConnect( const char *path ) {
#ifdef _WIN32
	Com_Printf( "WARNING: sv_control is not supported on Windows\n" );
#else
	struct sockaddr_un	addr;
	int					fd;

	if ( strlen( path ) >= sizeof( addr.sun_path ) ) {
		Com_Printf( "WARNING: sv_control path is too long, events disabled\n" );
		return;
	}
	Com_Memset( &addr, 0, sizeof( addr ) );
	addr.sun_family = AF_UNIX;
	Q_strncpyz( addr.sun_path, path, sizeof( addr.sun_path ) );

	fd = socket( AF_UNIX, SOCK_STREAM, 0 );
	if ( fd < 0 || connect( fd, (struct sockaddr *)&addr, sizeof( addr ) ) < 0 ) {
		Com_Printf( "WARNING: could not connect to sv_control %s: %s, events disabled\n", path, strerror( errno ) );
		if ( fd >= 0 ) {
			close( fd );
		}
		return;
	}
	// the server must never stall on a supervisor that stopped reading
	if ( fcntl( fd, F_SETFL, fcntl( fd, F_GETFL, 0 ) | O_NONBLOCK ) < 0 ) {
		Com_Printf( "WARNING: could not make sv_control %s nonblocking: %s, events disabled\n", path, strerror( errno ) );
		close( fd );
		return;
	}
	controlFd = fd;
#endif
}

void SV_EventsInit( void ) {
	sv_control = Cvar_Get( "sv_control", "", CVAR_INIT );
	Cvar_SetDescription( sv_control, "Unix socket to connect to for MessagePack server events (and WebRTC signaling); empty disables" );
	msgpack_sbuffer_init( &eventBuf );
	msgpack_packer_init( &eventPk, &eventBuf, msgpack_sbuffer_write );
	if ( sv_control->string[0] ) {
		SV_ControlConnect( sv_control->string );
	}

#ifdef USE_WEBRTC
	if ( controlFd >= 0 ) {
		msgpack_unpacker_init( &signalUnpacker, 4096 );
		signalsOpen = qtrue;
	}
#endif
}

void SV_EventsReady( void ) {
	SV_DefragReady();
	Com_Memset( lastSlots, 0, sizeof( lastSlots ) );
	lastIntermission = qfalse;
	if ( !EV_Enabled() ) {
		return;
	}
	EV_Begin( "ready", 1 );
	EV_Str( "map", sv_mapname->string );
	EV_End();
}

void SV_EventsFrame( void ) {
	int			i;
	qboolean	scoresChanged = qfalse;
	qboolean	intermission;
	client_t	*cl;
	eventSlot_t	*last;

	if ( !EV_Enabled() ) {
		return;
	}

#ifdef USE_WEBRTC
	SV_ReadSignals();
	SV_EmitSignals();
#endif

	if ( sv.state != SS_GAME ) {
		return;
	}

	for ( i = 0, cl = svs.clients; i < sv_maxclients->integer; i++, cl++ ) {
		qboolean	present = cl->state >= CS_CONNECTED;
		qboolean	wasPresent;
		const char	*addr = present ? EV_ClientAddr( cl ) : "";

		last = &lastSlots[i];
		wasPresent = last->state >= CS_CONNECTED;

		// a new connection in a slot, possibly replacing a different one
		if ( wasPresent && ( !present || strcmp( addr, last->addr ) ) ) {
			EV_Begin( "drop", 1 );
			EV_Int( "slot", i );
			EV_End();
			wasPresent = qfalse;
			last->state = CS_FREE;
		}
		if ( present && !wasPresent ) {
			EV_Begin( "connect", 2 );
			EV_Int( "slot", i );
			EV_Str( "addr", addr );
			EV_End();
		}
		if ( cl->state == CS_ACTIVE && last->state != CS_ACTIVE ) {
			EV_Begin( "active", 1 );
			EV_Int( "slot", i );
			EV_End();
		}
		if ( cl->state == CS_ACTIVE ) {
			int score = EV_ClientScore( i );

			if ( last->state != CS_ACTIVE || score != last->score ) {
				scoresChanged = qtrue;
			}
			last->score = score;
		} else if ( last->state == CS_ACTIVE ) {
			scoresChanged = qtrue;
		}

		// zombies are on their way out; report them as gone
		last->state = cl->state == CS_ZOMBIE ? CS_FREE : cl->state;
		Q_strncpyz( last->addr, addr, sizeof( last->addr ) );
	}

	if ( scoresChanged ) {
		EV_Begin( "scores", 1 );
		EV_Players( qfalse );
		EV_End();
	}
	SV_DefragFrame();

	// CS_INTERMISSION is set by the game module's LogExit when the
	// fraglimit/timelimit is hit; the scores at that moment are final.
	intermission = atoi( sv.configstrings[CS_INTERMISSION] ) != 0;
	if ( intermission && !lastIntermission ) {
		EV_Begin( "intermission", 1 );
		EV_Players( qtrue );
		EV_End();
	}
	lastIntermission = intermission;
}

void SV_EventsMovement( int slot, int milliseconds, const char *checksum ) {
	if ( !EV_Enabled() ) return;
	/* Private TAS events are deliberately outside the public event protocol. */
#if !defined(DEDICATED) && !defined(__EMSCRIPTEN__)
	if ( *Cvar_VariableString("cl_tasScript") && !Cvar_VariableIntegerValue("net_enabled")
		&& sv_maxclients->integer == 1 && svs.clients[slot].netchan.remoteAddress.type == NA_LOOPBACK ) {
		EV_Begin( "movement-tas", 6 );
		Cvar_Set("cl_tasComplete", "1");
	} else
#endif
	EV_Begin( "movement", 6 );
	EV_Int( "slot", slot );
	EV_Str( "addr", EV_ClientAddr( &svs.clients[slot] ) );
	EV_Str( "map", sv_mapname->string );
	EV_Int( "milliseconds", milliseconds );
	EV_Str( "course", checksum );
	EV_Str( "rules", "df19125-vq3-32ms-v1" );
	EV_End();
}
