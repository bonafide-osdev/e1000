//              ---- e1000.h ----
// this source code (making up part of the e1000 driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

#ifndef e1000_h
#define e1000_h

#include <pthread.h>
#include "sys/types.h"
#include "net/net.h"

#define E1000_VENDOR 0x8086

// The cards that we know. (The ones that end with LM or V are part of Intel's chipsets: they share the network
// socket with the chipset's own firmware)
#define E1000_82540EM 0x100E // (qemu's usual one)
#define E1000_82545EM 0x100F
#define E1000_82544GC 0x100C
#define E1000_82574L 0x10D3 // (qemu's e1000e)
#define E1000_82579LM 0x1502
#define E1000_82579V 0x1503

// Its registers. (These are all in Intel's manual for the 8254x, but for those that say something else)
#define CTRL    0x0000
#define STATUS  0x0008
#define EXTCNF  0x0F00 // (only the chipsets' have this)
#define ICR     0x00C0 // (reading this clears it)
#define IMS     0x00D0 // (1s turn interrupts on)
#define IMC     0x00D8 // (and off)
#define RCTL    0x0100
#define TCTL    0x0400
#define TIPG    0x0410
#define RDBAL   0x2800 // (where the receive descriptors are)
#define RDBAH   0x2804
#define RDLEN   0x2808
#define RDH     0x2810
#define RDT     0x2818
#define RXDCTL  0x2828
#define TDBAL   0x3800
#define TDBAH   0x3804
#define TDLEN   0x3808
#define TDH     0x3810
#define TDT     0x3818
#define TXDCTL  0x3828
#define MTA     0x5200 // (which multicasts to receive: 128 of them)
#define RAL     0x5400 // (the MAC address)
#define RAH     0x5404
#define REGISTERS 0x5800 // (how much of its memory we use)

#define CTRL_LRST       0x00000008
#define CTRL_ASDE       0x00000020 // (find out the link's speed)
#define CTRL_SLU        0x00000040 // (turn the link on)
#define CTRL_ILOS       0x00000080
#define CTRL_FRCSPD     0x00000800 // (don't find out its speed)
#define CTRL_FRCDPX     0x00001000
#define CTRL_RST        0x04000000
#define CTRL_VME        0x40000000
#define CTRL_PHY_RST    0x80000000

#define STATUS_FD       0x00000001 // (both ways at once)
#define STATUS_LU       0x00000002 // (there's a link)
#define STATUS_SPEED(s) ((s) >> 6 & 3) // 10, 100, and both of the others are 1000

#define EXTCNF_SWFLAG   0x00000020 // (we have what's shared with the firmware)

#define DCTL_ENABLE     0x02000000 // (RXDCTL and TXDCTL: use the descriptors. The older ones always do)

#define RAH_VALID       0x80000000

#define RCTL_EN         0x00000002
#define RCTL_BAM        0x00008000 // broadcasts
#define RCTL_SECRC      0x04000000 // (leave out the CRC. The buffers are 2 KB, which is 0)

#define TCTL_EN         0x00000002
#define TCTL_PSP        0x00000008 // (make short ones long enough)
#define TCTL_CT         (0x10 << 4)
#define TCTL_COLD       (0x40 << 12)
#define TIPG_COPPER     (10 | (10 << 10) | (10 << 20))

// Interrupts
#define INT_TXDW        0x01 // it's sent something
#define INT_LSC         0x04 // the link's changed
#define INT_RXDMT0      0x10 // there aren't many receive descriptors left
#define INT_RXO         0x40 // there weren't any
#define INT_RXT0        0x80 // it's received something

struct rx_descriptor {
	u64 address;
	u16 length;
	u16 checksum;
	u8 status;
	u8 errors;
	u16 special;
};
#define RX_DONE 1 // (status)
#define RX_LAST 2 // (it's the end of a packet)

struct tx_descriptor {
	u64 address;
	u16 length;
	u8 checksum_offset;
	u8 command;
	u8 status;
	u8 checksum_start;
	u16 special;
};
#define TX_LAST 1 // (command: it's a whole packet)
#define TX_CRC 2 // (add the CRC)
#define TX_REPORT 8 // (say when it's done)
#define TX_DONE 1 // (status)

// (there have to be a multiple of 8 of each)
#define RX_COUNT 64 // (one connection can send more than 20 at once, and what there's no room for is lost)
#define TX_COUNT 32
#define BUFFER_SIZE 2048

// The memory that it shares with the card
struct shared {
	volatile struct rx_descriptor rx[RX_COUNT];
	volatile struct tx_descriptor tx[TX_COUNT];
	u8 rx_data[RX_COUNT][BUFFER_SIZE] __attribute__((aligned(16)));
	u8 tx_data[TX_COUNT][BUFFER_SIZE];
};

struct nic {
	u32 id; // what devmgr calls this device
	u16 model; // E1000_82540EM, ...
	bool ready; // is it working yet ?
	u32 net_id; // what net calls it (0: net doesn't know about it yet)
	pthread_mutex_t lock; // (its interrupts have a thread, and packets to send don't come from that)
	pointer base; // where its registers are
	volatile u32 *registers;
	u8 irq;
	u8 mac[6];
	struct shared *shared;
	u32 physical; // where the card finds that
	unsigned rx_next; // the descriptor that the next packet will be in
	// How many packets have been queued, and how many of those are done
	unsigned tx_queue, tx_complete;
	union { // the last one
		net_data packet;
		u8 space[sizeof(net_data) + NET_MAX_PACKET];
	} received;
};

// Start one. (base and irq have to be set)
bool e1000_init(struct nic *n);

// It got a packet (this is in main.c)
void e1000_new_packet(struct nic *n, net_data *packet);

// Queue a packet to be sent. false: there isn't room for it
bool e1000_send_packet(struct nic *n, const void *packet, size_t length);

// Deal with everything that the card wants us to
void e1000_interrupt(struct nic *n);

#endif
