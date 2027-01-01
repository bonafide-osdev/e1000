//              ---- e1000.c ----
// this source code (making up part of the e1000 driver)
// is copyright 2026-2027 Scott Parlane
// SPDX-License-Identifier: GPL-3.0-only

#include <stddef.h>
#include "sys/os.h"
#include "string.h"
#include "extra/diag.h"
#include "extra/dma.h"
#include "devmgr/devmgr.h"

#include "e1000.h"

const struct model e1000_models[] = {
	{ 0x100E, kind_pci }, // 82540EM (qemu's usual one)
	{ 0x100F, kind_pci }, // 82545EM
	{ 0x100C, kind_pci }, // 82544GC
	{ 0x10D3, kind_express }, // 82574L (qemu's e1000e)
	// 82567LM, LF and V: with ICH9, and then ICH10
	{ 0x10BF, kind_82567 }, { 0x10CB, kind_82567 }, { 0x10E5, kind_82567 }, { 0x10F5, kind_82567 },
	{ 0x10CC, kind_82567 }, { 0x10CD, kind_82567 }, { 0x10CE, kind_82567 },
	{ 0x10DE, kind_82567 }, { 0x10DF, kind_82567 }, { 0x1525, kind_82567 },
	{ 0x1502, kind_chipset }, { 0x1503, kind_chipset }, // 82579LM and V
	// I219-LM and V
	{ 0x156F, kind_i219_first }, { 0x1570, kind_i219_first }, { 0x15B7, kind_i219_first }, { 0x15B8, kind_i219_first },
	{ 0x15B9, kind_i219_first }, { 0x15D6, kind_i219_first }, { 0x15D7, kind_i219_first }, { 0x15D8, kind_i219_first },
	{ 0x15E3, kind_i219_first },
	{ 0x15BB, kind_i219 }, { 0x15BC, kind_i219 }, { 0x15BD, kind_i219 }, { 0x15BE, kind_i219 },
	{ 0x15DF, kind_i219 }, { 0x15E0, kind_i219 }, { 0x15E1, kind_i219 }, { 0x15E2, kind_i219 },
	{ 0x0D4C, kind_i219 }, { 0x0D4D, kind_i219 }, { 0x0D4E, kind_i219 }, { 0x0D4F, kind_i219 },
	{ 0x0D53, kind_i219 }, { 0x0D55, kind_i219 }, { 0x15F4, kind_i219 }, { 0x15F5, kind_i219 },
	{ 0x15F9, kind_i219 }, { 0x15FA, kind_i219 }, { 0x15FB, kind_i219 }, { 0x15FC, kind_i219 },
	{ 0x1A1C, kind_i219 }, { 0x1A1D, kind_i219 }, { 0x1A1E, kind_i219 }, { 0x1A1F, kind_i219 },
	{ 0x0DC5, kind_i219 }, { 0x0DC6, kind_i219 }, { 0x0DC7, kind_i219 }, { 0x0DC8, kind_i219 },
	{ 0x15F2, kind_i226 }, { 0x15F3, kind_i226 }, // I225-LM and V
	{ 0x125B, kind_i226 }, { 0x125C, kind_i226 }, // I226-LM and V
};
const size_t e1000_model_count = sizeof(e1000_models) / sizeof(e1000_models[0]);

static u32 reg_read(const struct nic *n, u32 reg){
	return n->registers[reg / 4];
}

static void reg_write(const struct nic *n, u32 reg, u32 value){
	n->registers[reg / 4] = value;
}

// What's been written to memory has to be there before the card's told about it. (x86 writes
// in order: it's just the compiler that wouldn't)
static void barrier(void){
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
}

// Which packets has it finished with ?
static void sent(struct nic *n){
	while(n->tx_complete != n->tx_queue && (n->shared->tx[n->tx_complete % TX_COUNT].status & TX_DONE)){
		n->tx_complete++;
	}
}

static bool queue_packet(struct nic *n, const void *packet, size_t length){
	const unsigned i = n->tx_queue % TX_COUNT;
	sent(n); // (its interrupt could be on the way)
	if(n->tx_queue - n->tx_complete >= TX_COUNT - 1){ // (if they were all used, it'd look like none are)
		printf("E1000: too many packets at once\n");
		return false;
	}
	if(length == 0 || length > NET_MAX_PACKET){
		printf("E1000: can't send a packet of %u bytes\n", (unsigned)length);
		return false;
	}
	memcpy(n->shared->tx_data[i], packet, length);
	volatile struct tx_descriptor *d = &n->shared->tx[i];
	d->length = length;
	d->status = 0;
	d->command = TX_LAST | TX_CRC | TX_REPORT;
	barrier();
	n->tx_queue++;
	reg_write(n, TDT, n->tx_queue % TX_COUNT); // (this starts it)
	return true;
}

bool e1000_send_packet(struct nic *n, const void *packet, size_t length){
	pthread_mutex_lock(&n->lock);
	bool queued = queue_packet(n, packet, length);
	pthread_mutex_unlock(&n->lock);
	return queued;
}

// Is it one of the PCI Express ones ? They're nearly the same
static bool is_newer(const struct nic *n){
	return n->kind != kind_pci;
}

// These share the network socket with the chipset's own firmware
static bool is_in_chipset(const struct nic *n){
	return n->kind == kind_82567 || n->kind == kind_chipset || n->kind == kind_i219_first || n->kind == kind_i219;
}

static void received(struct nic *n){
	while(n->shared->rx[n->rx_next].status & RX_DONE){
		volatile struct rx_descriptor *d = &n->shared->rx[n->rx_next];
		barrier();
		const size_t length = d->length;
		// (a packet that needs more than one is longer than net wants)
		if((d->status & RX_LAST) && d->errors == 0 && length <= NET_MAX_PACKET && n->net_id != 0){
			net_data *packet = &n->received.packet;
			memcpy(packet->data, n->shared->rx_data[n->rx_next], length);
			packet->length = length;
			e1000_new_packet(n, packet);
		}
		d->status = 0;
		barrier();
		reg_write(n, RDT, n->rx_next); // (the card can have it back)
		n->rx_next = (n->rx_next + 1) % RX_COUNT;
	}
}

static void print_link(const struct nic *n){
	static const unsigned speeds[] = { 10, 100, 1000, 1000 };
	const u32 status = reg_read(n, STATUS);
	if(status & STATUS_LU){
		const bool faster = n->kind == kind_i226 && STATUS_SPEED(status) >= 2 && (status & STATUS_2500);
		printf("E1000: nic %u has a link: %u Mb/s%s\n", (unsigned)n->id, faster ? 2500 : speeds[STATUS_SPEED(status)],
			(status & STATUS_FD) ? "" : ", one way at a time");
	}else{
		printf("E1000: nic %u hasn't got a link\n", (unsigned)n->id);
	}
}

void e1000_interrupt(struct nic *n){
	u32 why;
	pthread_mutex_lock(&n->lock);
	while((why = reg_read(n, ICR)) != 0){ // (0: it was for another device)
		if(why & INT_TXDW){
			sent(n);
		}
		if(why & (INT_RXT0 | INT_RXDMT0 | INT_RXO)){
			received(n);
		}
		if(why & INT_LSC){
			// (it might not have been, when it was started)
			reg_write(n, CTRL, reg_read(n, CTRL) | CTRL_SLU);
			print_link(n);
		}
	}
	pthread_mutex_unlock(&n->lock);
}

// The chipset's firmware could be using the part that's connected to the wire, so say that we are, as the reset
// changes that too. (It's best to carry on if this doesn't work, as other systems' drivers do)
static void take_shared(const struct nic *n){
	for(int i = 0; i < 100 && (reg_read(n, EXTCNF) & EXTCNF_SWFLAG); i++){
		thread_sleep(10);
	}
	reg_write(n, EXTCNF, reg_read(n, EXTCNF) | EXTCNF_SWFLAG);
	for(int i = 0; i < 100 && !(reg_read(n, EXTCNF) & EXTCNF_SWFLAG); i++){
		thread_sleep(10);
	}
	if(!(reg_read(n, EXTCNF) & EXTCNF_SWFLAG)){
		printf("E1000: the firmware won't share the nic\n");
	}
}

static void give_shared(const struct nic *n){
	reg_write(n, EXTCNF, reg_read(n, EXTCNF) & ~EXTCNF_SWFLAG);
}

// If an I219 is reset while it still has descriptors, it stops until all of PCI is reset. A driver that crashed
// leaves some, and pci says if they matter. So it's given one more packet to send, which gets it past the others,
// and then what it has for receiving is dropped. (FreeBSD's driver does the same)
static void flush_descriptors(struct nic *n){
	const u32 size = reg_read(n, TDLEN);
	const u32 next = reg_read(n, TDT);
	if(size != 0 && size <= sizeof(n->shared->tx) && next < size / sizeof(struct tx_descriptor)){
		// (the old ones are in the other driver's memory, so all of these are ours. What's in them doesn't matter)
		for(unsigned i = 0; i < TX_COUNT; i++){
			volatile struct tx_descriptor *d = &n->shared->tx[i];
			d->address = n->physical + offsetof(struct shared, tx_data);
			d->length = 512;
			d->command = TX_CRC;
		}
		barrier();
		reg_write(n, TDBAL, n->physical + offsetof(struct shared, tx));
		reg_write(n, TDBAH, 0);
		reg_write(n, TCTL, TCTL_EN | TCTL_PSP | TCTL_CT | TCTL_COLD);
		reg_write(n, TDT, (next + 1) % (size / sizeof(struct tx_descriptor)));
		thread_sleep(1);
		reg_write(n, TCTL, 0);
	}
	reg_write(n, RXDCTL, (reg_read(n, RXDCTL) & ~RXDCTL_THRESHOLDS) | RXDCTL_FLUSH);
	reg_write(n, RCTL, RCTL_EN); // (it only changes that when this is on)
	reg_read(n, STATUS);
	thread_sleep(1);
	reg_write(n, RCTL, 0);
	thread_sleep(1);
	memset(n->shared, 0, sizeof(struct shared));
}

// ---- The 82567's PHY ----
// The others' do what we want when they've been reset. (This is a part of its own, and the BIOS could have turned it off)
static bool phy_do(const struct nic *n, u32 what, u16 *value){
	reg_write(n, MDIC, what);
	for(int i = 0; i < 10; i++){
		const u32 answer = reg_read(n, MDIC);
		if(answer & MDIC_READY){
			*value = answer;
			return !(answer & MDIC_ERROR);
		}
		thread_sleep(1);
	}
	return false;
}

static u16 phy_read(const struct nic *n, u32 phy, u32 reg){
	u16 value;
	return phy_do(n, MDIC_READ | MDIC_PHY(phy) | MDIC_REG(reg), &value) ? value : 0xFFFF;
}

static void phy_write(const struct nic *n, u32 phy, u32 reg, u16 value){
	u16 unused;
	if(!phy_do(n, MDIC_WRITE | MDIC_PHY(phy) | MDIC_REG(reg) | value, &unused)){
		printf("E1000: couldn't tell the PHY something\n");
	}
}

static void start_phy(const struct nic *n){
	u32 id = 0, phy;
	take_shared(n);
	for(phy = 0; phy < 8; phy++){
		id = (u32)phy_read(n, phy, MII_ID1) << 16 | phy_read(n, phy, MII_ID2);
		if(PHY_82567(id)){
			break;
		}
	}
	if(phy == 8){
		printf("E1000: couldn't find nic %u's PHY\n", (unsigned)n->id); // (the link could still work)
	}else{
		const u16 control = phy_read(n, phy, MII_CONTROL);
		printf("E1000: nic %u's PHY is %x at %u, control 0x%x, status 0x%x\n", (unsigned)n->id, (unsigned)id, (unsigned)phy,
			control, phy_read(n, phy, MII_STATUS));
		phy_write(n, phy, MII_ADVERTISE, phy_read(n, phy, MII_ADVERTISE) | ADVERTISE_ALL);
		phy_write(n, phy, MII_GIGABIT, phy_read(n, phy, MII_GIGABIT) | GIGABIT_FD);
		phy_write(n, phy, MII_CONTROL, (control & ~(CONTROL_OFF | CONTROL_ISOLATE)) | CONTROL_ASK | CONTROL_RESTART);
	}
	give_shared(n);
}

// Can it be reset too ? (Not if the firmware's using it)
static bool can_reset_phy(const struct nic *n){
	for(int i = 0; i < 30; i++){
		if(reg_read(n, FWSM) & FWSM_PHY_RESET){
			return true;
		}
		thread_sleep(10);
	}
	return false;
}

static void phy_was_reset(const struct nic *n){
	for(int i = 0; i < 150 && !(reg_read(n, STATUS) & STATUS_LAN_READY); i++){
		thread_sleep(10);
	}
	reg_write(n, STATUS, reg_read(n, STATUS) & ~(STATUS_LAN_READY | STATUS_PHY_RESET));
}

static bool reset(struct nic *n){
	const bool phy_too = n->kind == kind_82567 && can_reset_phy(n);
	reg_write(n, IMC, 0xFFFFFFFF);
	reg_write(n, RCTL, 0);
	reg_write(n, TCTL, 0);
	if(is_in_chipset(n)){ // (if it's reset in the middle of using memory, the whole computer can stop)
		reg_write(n, CTRL, reg_read(n, CTRL) | CTRL_NO_MASTER);
		for(int i = 0; i < 10 && (reg_read(n, STATUS) & STATUS_MASTER); i++){
			thread_sleep(10);
		}
	}
	thread_sleep(20); // (it could be in the middle of a packet)
	if(n->kind == kind_i219_first || n->kind == kind_i219){
		reg_write(n, FEXTNVM11, reg_read(n, FEXTNVM11) | FEXTNVM11_NO_MULR);
		if(n->flush){
			printf("E1000: getting rid of what nic %u was doing\n", (unsigned)n->id);
			flush_descriptors(n);
		}
	}
	if(n->kind == kind_i226){
		reg_write(n, RXPBS, RXPBS_NORMAL);
		reg_write(n, TXPBS, TXPBS_NORMAL);
	}
	if(is_in_chipset(n)){
		take_shared(n);
		thread_sleep(20); // (what it has just read has to be over)
	}
	printf("E1000: resetting nic %u%s\n", (unsigned)n->id, phy_too ? ", and its PHY" : "");
	reg_write(n, CTRL, reg_read(n, CTRL) | CTRL_RST | (phy_too ? CTRL_PHY_RST : 0));
	// Its registers can't be used straight away: reading one of a chipset's too soon stops the whole computer. They need
	// 20 ms, and a sleep can be up to 10 ms shorter than it's asked to be
	thread_sleep(50);
	int tries = 100;
	do{
		thread_sleep(10);
		if(--tries == 0){
			return false;
		}
	}while(reg_read(n, CTRL) & CTRL_RST);
	printf("E1000: nic %u has been reset\n", (unsigned)n->id);
	if(phy_too){
		phy_was_reset(n);
	}
	if(is_in_chipset(n)){
		give_shared(n); // (the reset might have done this)
	}
	reg_write(n, IMC, 0xFFFFFFFF);
	reg_read(n, ICR);
	return true;
}

// It gets this from its EEPROM when it's reset
static bool get_mac(struct nic *n){
	const u32 low = reg_read(n, RAL), high = reg_read(n, RAH);
	for(int i = 0; i < 4; i++){
		n->mac[i] = low >> (i * 8);
	}
	n->mac[4] = high;
	n->mac[5] = high >> 8;
	return (high & RAH_VALID) != 0;
}

// Use the descriptors, whose DCTL is this. The I226 needs to have started to, before it's told how many there are
static void enable_descriptors(const struct nic *n, u32 dctl){
	reg_write(n, dctl, reg_read(n, dctl) | DCTL_ENABLE);
	for(int i = 0; n->kind == kind_i226 && i < 10 && !(reg_read(n, dctl) & DCTL_ENABLE); i++){
		thread_sleep(1);
	}
}

static void start_receiving(struct nic *n){
	for(unsigned i = 0; i < RX_COUNT; i++){
		n->shared->rx[i].address = n->physical + offsetof(struct shared, rx_data) + i * BUFFER_SIZE;
	}
	barrier();
	const int multicasts = is_in_chipset(n) ? 32 : 128;
	for(int i = 0; i < multicasts; i++){
		reg_write(n, MTA + i * 4, 0);
	}
	reg_write(n, RDBAL, n->physical + offsetof(struct shared, rx));
	reg_write(n, RDBAH, 0);
	reg_write(n, RDLEN, sizeof(n->shared->rx));
	reg_write(n, RDH, 0);
	if(is_newer(n)){
		enable_descriptors(n, RXDCTL);
	}
	reg_write(n, RDT, RX_COUNT - 1); // (it can use those before this one)
	reg_write(n, RCTL, RCTL_EN | RCTL_BAM | RCTL_SECRC);
}

static void start_sending(struct nic *n){
	for(unsigned i = 0; i < TX_COUNT; i++){
		n->shared->tx[i].address = n->physical + offsetof(struct shared, tx_data) + i * BUFFER_SIZE;
	}
	barrier();
	reg_write(n, TDBAL, n->physical + offsetof(struct shared, tx));
	reg_write(n, TDBAH, 0);
	reg_write(n, TDLEN, sizeof(n->shared->tx));
	reg_write(n, TDH, 0);
	reg_write(n, TDT, 0);
	if(is_newer(n)){
		enable_descriptors(n, TXDCTL);
	}
	if(n->kind == kind_82567){
		reg_write(n, CTRL_EXT, reg_read(n, CTRL_EXT) | CTRL_EXT_82567);
		reg_write(n, TXDCTL, (reg_read(n, TXDCTL) & ~(DCTL_WHEN | DCTL_PREFETCH)) | DCTL_82567 | DCTL_82567_PREFETCH);
		reg_write(n, GCR, reg_read(n, GCR) & ~GCR_NO_SNOOP);
		reg_write(n, TIPG, TIPG_82567);
		reg_write(n, TARC, reg_read(n, TARC) | TARC_82567);
	}
	if(n->kind == kind_i219_first){
		reg_write(n, IOSFPC, reg_read(n, IOSFPC) | IOSFPC_NO_DAMAGE);
		reg_write(n, TARC, (reg_read(n, TARC) & ~TARC_REQUESTS) | TARC_2_REQUESTS);
	}
	reg_write(n, TCTL, TCTL_EN | TCTL_PSP | TCTL_CT | TCTL_COLD | (n->kind == kind_82567 ? TCTL_MULR : 0));
	if(!is_newer(n)){
		reg_write(n, TIPG, TIPG_COPPER); // (the others start with what's right for them)
	}
}

bool e1000_init(struct nic *n){
	printf("E1000: registers @ 0x%x, irq = %u\n", (unsigned)n->base, n->irq);
	if(pthread_mutex_init(&n->lock, NULL) != 0){
		printf("E1000: FAILURE making a lock\n");
		return false;
	}
	n->registers = palloc(n->base, REGISTERS);
	if(n->registers == NULL){
		printf("E1000: FAILURE getting its registers\n");
		return false;
	}
	n->shared = dma_alloc(sizeof(struct shared), &n->physical);
	if(n->shared == NULL){
		printf("E1000: FAILURE getting memory for the card\n");
		return false;
	}
	if(reg_read(n, STATUS) == 0xFFFFFFFF || !reset(n)){
		printf("E1000: FAILURE resetting the card\n");
		return false;
	}
	devmgr_dev_was_reset(n->id);
	if(!get_mac(n)){
		printf("E1000: FAILURE, it doesn't have a MAC\n");
		return false;
	}
	reg_write(n, CTRL, (reg_read(n, CTRL) & ~(CTRL_LRST | CTRL_ILOS | CTRL_FRCSPD | CTRL_FRCDPX | CTRL_VME | CTRL_PHY_RST)) | CTRL_ASDE | CTRL_SLU);
	if(n->kind == kind_82567){
		start_phy(n);
	}
	start_receiving(n);
	start_sending(n);
	reg_write(n, IMS, INT_TXDW | INT_LSC | INT_RXDMT0 | INT_RXO | INT_RXT0);
	printf("E1000: its MAC is %02x:%02x:%02x:%02x:%02x:%02x\n",
		n->mac[0], n->mac[1], n->mac[2], n->mac[3], n->mac[4], n->mac[5]);
	return true;
}
