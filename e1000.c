//              ---- e1000.c ----
// this source code (making up part of the e1000 driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

#include <stddef.h>
#include "sys/os.h"
#include "string.h"
#include "extra/diag.h"
#include "extra/dma.h"
#include "devmgr/devmgr.h"

#include "e1000.h"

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
	return n->model == E1000_82574L || n->model == E1000_82579LM || n->model == E1000_82579V;
}

static bool is_in_chipset(const struct nic *n){
	return n->model == E1000_82579LM || n->model == E1000_82579V;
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
		printf("E1000: nic %u has a link: %u Mb/s%s\n", (unsigned)n->id, speeds[STATUS_SPEED(status)],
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
// changes that too. (It's best to carry on if this doesn't work, as Linux's driver does)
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

static bool reset(const struct nic *n){
	reg_write(n, IMC, 0xFFFFFFFF);
	reg_write(n, RCTL, 0);
	reg_write(n, TCTL, 0);
	thread_sleep(10); // (it could be in the middle of a packet)
	if(is_in_chipset(n)){
		take_shared(n);
	}
	reg_write(n, CTRL, reg_read(n, CTRL) | CTRL_RST);
	int tries = 100;
	do{
		thread_sleep(10); // (its registers can't be used straight away)
		if(--tries == 0){
			return false;
		}
	}while(reg_read(n, CTRL) & CTRL_RST);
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
		reg_write(n, RXDCTL, reg_read(n, RXDCTL) | DCTL_ENABLE);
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
		reg_write(n, TXDCTL, reg_read(n, TXDCTL) | DCTL_ENABLE);
	}
	reg_write(n, TCTL, TCTL_EN | TCTL_PSP | TCTL_CT | TCTL_COLD);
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
	if(reg_read(n, STATUS) == 0xFFFFFFFF || !reset(n)){
		printf("E1000: FAILURE resetting the card\n");
		return false;
	}
	devmgr_dev_was_reset(n->id);
	if(!get_mac(n)){
		printf("E1000: FAILURE, it doesn't have a MAC\n");
		return false;
	}
	n->shared = dma_alloc(sizeof(struct shared), &n->physical);
	if(n->shared == NULL){
		printf("E1000: FAILURE getting memory for the card\n");
		return false;
	}
	reg_write(n, CTRL, (reg_read(n, CTRL) & ~(CTRL_LRST | CTRL_ILOS | CTRL_FRCSPD | CTRL_FRCDPX | CTRL_VME | CTRL_PHY_RST)) | CTRL_ASDE | CTRL_SLU);
	start_receiving(n);
	start_sending(n);
	reg_write(n, IMS, INT_TXDW | INT_LSC | INT_RXDMT0 | INT_RXO | INT_RXT0);
	printf("E1000: its MAC is %02x:%02x:%02x:%02x:%02x:%02x\n",
		n->mac[0], n->mac[1], n->mac[2], n->mac[3], n->mac[4], n->mac[5]);
	return true;
}
