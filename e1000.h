//              ---- e1000.h ----
// this source code (making up part of the e1000 driver)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

#ifndef e1000_h
#define e1000_h

#include <pthread.h>
#include "sys/types.h"
#include "net/net.h"

#define E1000_VENDOR 0x8086

// The sorts of card that we know. Each is nearly the same as the one before. (e1000.c has their ids)
enum kind {
	kind_pci, // the 8254x
	kind_express, // the 82574L
	kind_82567, // it's part of the chipsets before those: ICH9 and ICH10
	kind_chipset, // the 82579, which is part of Intel's 6 and 7 series chipsets
	kind_i219_first, // the I219 in the 100 and 200 series, which has a few more faults
	kind_i219, // and in those since
	kind_i226, // the I225 and I226: 2.5 Gb/s, and a card again
};

struct model {
	u16 id;
	u8 kind;
};
extern const struct model e1000_models[];
extern const size_t e1000_model_count;

// Its registers. (These are all in Intel's manual for the 8254x, but for those that say something else)
#define CTRL    0x0000
#define STATUS  0x0008
#define CTRL_EXT 0x0018
#define MDIC    0x0020 // (the way to the PHY's registers: it's what is connected to the wire)
#define EXTCNF  0x0F00 // (only the chipsets' have this)
#define IOSFPC  0x0F28 // (this and TARC are only for the first I219s. They're in FreeBSD's driver)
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
#define RXPBS   0x2404 // (how much of its own memory is for receiving, and sending. Only for the I226)
#define TXPBS   0x3404
#define TDBAL   0x3800
#define TDBAH   0x3804
#define TDLEN   0x3808
#define TDH     0x3810
#define TDT     0x3818
#define TXDCTL  0x3828
#define TARC    0x3840
#define MTA     0x5200 // (which multicasts to receive: 128 of them)
#define RAL     0x5400 // (the MAC address)
#define RAH     0x5404
#define GCR     0x5B00 // (how it uses PCI Express)
#define FWSM    0x5B54 // (what the chipset's firmware says)
#define FEXTNVM11 0x5BBC // (only the I219s have it. It's in FreeBSD's driver)
#define REGISTERS 0x6000 // (how much of its memory we use)

#define CTRL_NO_MASTER  0x00000004 // (stop using the system's memory)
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
#define STATUS_2500     0x00400000 // (the I226, when that says 1000: it's 2500)

#define STATUS_MASTER   0x00080000 // (it still is)
#define STATUS_LAN_READY 0x00000200 // (the 82567: its PHY has been set up again, after a reset)
#define STATUS_PHY_RESET 0x00000400 // (and it was reset, until we write a 0)
#define FWSM_PHY_RESET  0x00000040 // (we can reset the PHY)

// Its PHY's. These are the same for all of them (IEEE 802.3)
#define MDIC_REG(r)     ((u32)(r) << 16)
#define MDIC_PHY(p)     ((u32)(p) << 21)
#define MDIC_WRITE      0x04000000
#define MDIC_READ       0x08000000
#define MDIC_READY      0x10000000
#define MDIC_ERROR      0x40000000
#define MII_CONTROL     0
#define MII_STATUS      1
#define MII_ID1         2
#define MII_ID2         3
#define MII_ADVERTISE   4 // (what we can do)
#define MII_GIGABIT     9
#define CONTROL_RESTART 0x0200 // (find out what the other end can do again)
#define CONTROL_ISOLATE 0x0400
#define CONTROL_OFF     0x0800
#define CONTROL_ASK     0x1000 // (find that out at all)
#define ADVERTISE_ALL   0x01E0 // (10 and 100, both ways at once or not)
#define GIGABIT_FD      0x0200
#define PHY_82567(id)   (((id) & 0xFFFFFFF0) == 0x01410CB0)

// (bits that Intel says to set, for the 82567. They're in FreeBSD's driver)
#define CTRL_EXT_82567  0x00400000
#define DCTL_82567      0x01410000 // (say when each one's been sent, not once there are several)
#define DCTL_WHEN       0x003F0000 // (how many it'd wait for)
#define DCTL_PREFETCH   0x0000003F
#define DCTL_82567_PREFETCH 31
#define TARC_82567      0x0D800000
#define TIPG_82567      (8 | (8 << 10) | (6 << 20))
#define GCR_NO_SNOOP    0x0000003F // (what it reads from memory could still only be in the processor's cache, unless these are off)

#define EXTCNF_SWFLAG   0x00000020 // (we have what's shared with the firmware)

#define DCTL_ENABLE     0x02000000 // (RXDCTL and TXDCTL: use the descriptors. The older ones always do)

#define IOSFPC_NO_DAMAGE 0x00010000 // (without this, what's sent can be damaged)
#define TARC_REQUESTS   0x30000000 // (how many reads of memory it can have waiting)
#define TARC_2_REQUESTS 0x20000000 // (it can stop if there are 3)
#define FEXTNVM11_NO_MULR 0x00002000 // (this has to be set before a reset)

// The I219's PCI configuration: does it have descriptors that have to be got rid of before it's reset ?
#define PCI_RINGS       0xE4
#define PCI_RINGS_FLUSH 0x0100

#define RXPBS_NORMAL    0x000000A2 // (what these are when it's switched on: a reset doesn't change them back)
#define TXPBS_NORMAL    0x04000014

#define RXDCTL_THRESHOLDS 0x00003FFF
#define RXDCTL_FLUSH    0x0100011F // (get 31 at once, and count descriptors)

#define RAH_VALID       0x80000000

#define RCTL_EN         0x00000002
#define RCTL_BAM        0x00008000 // broadcasts
#define RCTL_SECRC      0x04000000 // (leave out the CRC. The buffers are 2 KB, which is 0)

#define TCTL_EN         0x00000002
#define TCTL_MULR       0x10000000 // (it can ask for more than one thing from memory at once)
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
	u8 kind; // (one of enum kind)
	bool flush; // does it have to get rid of its descriptors, before it's reset ?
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
