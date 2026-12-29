/*
  Hatari - serialnet.c

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  A network on the serial port (Modem 1), for guests with TCP/IP but no
  network card: --rs232-net. The guest runs SLIP, CSLIP or PPP on the port
  (serial-ip.c), and its packets go to the same NAT as the network cards'
  (hostnet.c, the --nat options). No program on the host is needed.
*/
const char SerialNet_fileid[] = "Hatari serialnet.c";

#include <string.h>

#include "main.h"
#include "configuration.h"
#include "hostnet.h"
#include "log.h"
#include "netusbee.h"
#include "riebl.h"
#include "serial-ip.h"
#include "serialnet.h"
#include "timing.h"

/* The addresses of the NAT, see hostnet.c */
static const SerialIpConfig ip_config = {
	.gateway = { 10, 0, 2, 2 },
	.guest = { 10, 0, 2, 15 },
	.dns = { 10, 0, 2, 3 },
};

static hostnet_t *net;
static char net_spec[1024];
static char net_desc[128];
static int mode;		/* CNF_SERIAL_NET_* in use */
static SerialIp ip;
static bool sent;		/* the guest sent a packet */

/* Bytes for the guest. The next packet is only taken from the NAT when
 * these are gone, so TCP feels the speed of the line. One packet is cut
 * in 2 pieces at most, each byte may need 2. */
static uint8_t line[4 * SERIAL_IP_FRAME];
static int line_pos, line_len;


bool SerialNet_IsOn(void)
{
	return net != NULL;
}

static void to_line(void *opaque, const uint8_t *buf, int len)
{
	if (line_pos == line_len)
		line_pos = line_len = 0;
	if (len > (int)sizeof(line) - line_len)
	{
		memmove(line, line + line_pos, line_len - line_pos);
		line_len -= line_pos;
		line_pos = 0;
	}
	if (len > (int)sizeof(line) - line_len)
		return;		/* a guest that doesn't read: drop it */
	memcpy(line + line_len, buf, len);
	line_len += len;
}

static void to_net(void *opaque, const uint8_t *frame, int len)
{
	HostNet_Send(net, frame, len);
	sent = true;
}

static const SerialIpOps ip_ops = { to_line, to_net };

static int64_t now_ms(void)
{
	return Timing_GetTicks() / 1000;
}

static void start(void)
{
	static const SerialIpProto proto[] =
	{
		[CNF_SERIAL_NET_AUTO] = SERIAL_IP_AUTO,
		[CNF_SERIAL_NET_SLIP] = SERIAL_IP_SLIP,
		[CNF_SERIAL_NET_PPP] = SERIAL_IP_PPP,
	};
	SerialIpConfig cfg = ip_config;

	line_pos = line_len = 0;
	cfg.seed = (uint32_t)Timing_GetTicks();
	serial_ip_init(&ip, proto[mode], &cfg, &ip_ops, NULL, now_ms());
}

/* Packets from the NAT onto the line, while it is free. */
static void pump(void)
{
	uint8_t frame[HOSTNET_FRAME_MAX];
	int n, len;

	serial_ip_tick(&ip, now_ms());
	if (ip.ended)
		start();	/* the guest closed PPP: wait for the next one */
	for (n = 0; n < 64 && line_pos == line_len; n++)
	{
		len = HostNet_Recv(net, frame, sizeof(frame));
		if (len <= 0)
			break;
		serial_ip_net(&ip, frame, len);
	}
}

static void close_net(void)
{
	if (net)
		HostNet_Close(net);
	net = NULL;
	net_spec[0] = 0;
	net_desc[0] = 0;
}

void SerialNet_Apply(void)
{
	char spec[sizeof(net_spec)];
	int want = ConfigureParams.RS232.nSerialNet;

	if (want <= CNF_SERIAL_NET_NONE || want > CNF_SERIAL_NET_PPP)
	{
		close_net();
		return;
	}
	/* a network card has the host ports, when there is one */
	if (!NetUSBee_NatSpec(spec, sizeof(spec),
	                      !NetUSBee_Configured() && !Riebl_IsEnabled()))
		spec[0] = 0;
	if (spec[0])
	{
		size_t l = strlen(spec);
		snprintf(spec + l, sizeof(spec) - l, ",mtu=%d", SERIAL_IP_NET_MTU);
	}
	if (net && strcmp(spec, net_spec) == 0 && want == mode)
		return;
	close_net();
	mode = want;
	if (!spec[0])
		return;
	net = HostNet_Open(spec, NULL, NULL, net_desc, sizeof(net_desc));
	if (!net)
	{
		Log_AlertDlg(LOG_ERROR, "Serial port network: the NAT does not start (%s).", spec);
		return;
	}
	strcpy(net_spec, spec);
	start();
	Log_Printf(LOG_INFO, "Serial port network: %s\n", net_desc);
}

void SerialNet_UnInit(void)
{
	close_net();
}

void SerialNet_Reset(void)
{
	SerialNet_Apply();
	if (net)
		start();
}

void SerialNet_PutByte(uint8_t b)
{
	sent = false;
	serial_ip_line(&ip, &b, 1);
	if (sent)
		pump();		/* the answer may be there already */
}

int SerialNet_GetByte(void)
{
	int b;

	if (line_pos == line_len)
		return -1;
	b = line[line_pos++];
	if (line_pos == line_len)
		pump();
	return b;
}

void SerialNet_Vbl(void)
{
	if (net)
		pump();
}

void SerialNet_Info(char *buf, size_t len)
{
	const uint8_t *g = ip.guest;
	const char *proto = ip.proto == SERIAL_IP_SLIP ? "SLIP" : "PPP";

	if (!len)
		return;
	buf[0] = 0;
	if (!net)
		return;
	if (ip.up && ip.rx)
		snprintf(buf, len, "%s network, the guest is %d.%d.%d.%d, "
		         "%u packets from it, %u to it, %u bad",
		         proto, g[0], g[1], g[2], g[3], ip.rx, ip.tx, ip.bad);
	else if (ip.proto == SERIAL_IP_AUTO)
		snprintf(buf, len, "network, waits for the guest's SLIP or PPP");
	else
		snprintf(buf, len, "%s network, waits for the guest", proto);
}
