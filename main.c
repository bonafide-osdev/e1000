//              ---- main.c ----
// this source code (making up part of the e1000 driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

#include "sys/os.h"
#include "stdlib.h"
#include "string.h"
#include "extra/threads.h"
#include "extra/diag.h"
#include "devmgr/devmgr.h"
#include "net/net.h"
#include "net/driver.h"

#include "e1000.h"

// Any of the packets that devmgr or net sends
union packet {
	devmgr_packet header;
	devmgr_driver_find_device device;
	devmgr_device_get_info info;
	devmgr_driver_engine_connect engine;
	net_ident ident;
	net_data data;
	u8 space[sizeof(net_data) + NET_MAX_PACKET];
};

static struct nic **nics;
static size_t nic_count = 0;
static cap_id net_cap = { 0 }; // the engine that has us

static struct nic *add_nic(u32 id, u16 model){
	struct nic **t = realloc(nics, sizeof(struct nic *) * (nic_count + 1));
	if(t == NULL){
		return NULL;
	}
	nics = t;
	struct nic *nn = calloc(1, sizeof(struct nic));
	if(nn != NULL){
		nn->id = id;
		for(size_t i = 0; i < e1000_model_count; i++){
			if(e1000_models[i].id == model){
				nn->kind = e1000_models[i].kind;
			}
		}
		nics[nic_count++] = nn;
	}
	return nn;
}

static struct nic *find_nic(u32 id){
	for(size_t i = 0; i < nic_count; i++){
		if(nics[i]->id == id){
			return nics[i];
		}
	}
	return NULL;
}

// Ask devmgr something about a device
static void get_info(const struct nic *nn, devmgr_info_type what, u32 extra){
	if(!devmgr_dev_get_info(nn->id, what, extra)){
		printf("E1000: FAILURE asking devmgr about it\n");
	}
}

#define THREAD_STACK 0x4000

// Each one's interrupts have a thread
static void interrupts(void *param){
	struct nic *nn = param;
	while(wait_irq(nn->irq)){
		e1000_interrupt(nn);
	}
	printf("E1000: FAILURE, can't wait for IRQ %u\n", nn->irq);
}

// devmgr has found us a device
static void device_found(const devmgr_driver_find_device *ddfd){
	struct nic *nn = add_nic(ddfd->Did, ddfd->dev);
	if(nn == NULL){
		printf("E1000: no memory\n");
		return;
	}
	printf("E1000: found a nic (%u), which is a %x\n", nn->id, (unsigned)ddfd->dev);
	get_info(nn, devmgr_mem, 0); // (and its irq after that)
}

// Tell net about one that works
static void tell_net(const struct nic *nn){
	net_ident ni = {
		.header = { NET_IDENT_DEVICE, sizeof(ni) - sizeof(net_packet) },
		.drivid = nn->id,
	};
	memcpy(ni.mac, nn->mac, sizeof(ni.mac));
	if(!ipc_reply(net_cap, &ni, sizeof(ni), NULL, 0)){
		printf("E1000: couldn't talk to net\n");
	}
}

// net has us now
static void engine_connected(cap_id cap){
	net_cap = cap;
	for(size_t i = 0; i < nic_count; i++){
		if(nics[i]->ready){
			tell_net(nics[i]);
		}
	}
}

void e1000_new_packet(struct nic *nn, net_data *nd){
	nd->header.type = NET_PACKET_RECV;
	nd->header.data_length = sizeof(net_data) - sizeof(net_packet) + nd->length;
	nd->id = nn->net_id;
	if(!net_give_packet(net_cap, nd)){
		printf("E1000: couldn't give net a packet\n");
	}
}

static void handle_net_message(const union packet *p, size_t size){
	if(size == sizeof(p->ident) && p->header.type == NET_IDENT_DEVICE){
		struct nic *nn = find_nic(p->ident.drivid);
		if(nn != NULL){
			nn->net_id = p->ident.netid;
			printf("E1000: net's id for nic %u is %u\n", (unsigned)nn->id, (unsigned)nn->net_id);
		}
	}else if(size >= sizeof(p->data) && p->header.type == NET_PACKET_SEND && p->data.length <= size - sizeof(p->data)){
		struct nic *nn = find_nic(p->data.id);
		if(nn != NULL && nn->ready){
			e1000_send_packet(nn, p->data.data, p->data.length);
		}
	}else{
		printf("E1000: not sure about 0x%x\n", (unsigned)p->header.type);
	}
}

// devmgr has told us something about one
static void got_info(const devmgr_device_get_info *ddgi){
	struct nic *nn = find_nic(ddgi->Did);
	if(nn == NULL){
		printf("E1000: something is wrong, i dont know about device %u\n", ddgi->Did);
		return;
	}
	if(ddgi->dit == devmgr_mem && nn->base == 0 && ddgi->info.start != 0){
		nn->base = ddgi->info.start;
		if(nn->kind == kind_i219_first || nn->kind == kind_i219){
			get_info(nn, devmgr_cust, PCI_RINGS); // (and then its irq)
		}else{
			get_info(nn, devmgr_irq, DEVMGR_IRQ_MESSAGE);
		}
	}else if(ddgi->dit == devmgr_cust && ddgi->info.extra == PCI_RINGS && nn->irq == 0){
		nn->flush = (ddgi->info.start & PCI_RINGS_FLUSH) != 0;
		get_info(nn, devmgr_irq, DEVMGR_IRQ_MESSAGE);
	}else if(ddgi->dit == devmgr_irq && nn->base != 0 && nn->irq == 0 && ddgi->info.start != 0){
		nn->irq = ddgi->info.start;
		if(!e1000_init(nn)){
			return;
		}
		if(create_thread(interrupts, nn, THREAD_STACK).id == 0){
			printf("E1000: FAILURE starting a thread\n");
			return;
		}
		nn->ready = true;
		if(net_cap.id != 0){
			tell_net(nn);
		}
	}else{
		printf("E1000: not sure what to do with %u\n", ddgi->dit);
	}
}

int main(void){
	static union packet p;
	size_t s;
	bool ok = devmgr_driv_init("E1000", "Ethernet", "Networking");
	for(size_t i = 0; ok && i < e1000_model_count; i++){
		ok = devmgr_driv_find_devices(E1000_VENDOR, e1000_models[i].id);
	}
	if(!ok){
		printf("E1000: FAILURE telling devmgr about us\n");
		return 1;
	}
	printf("E1000: started\n");
	while(1){
		cap_id from = { CAP_ALL };
		s = ipc_recv(&from, &p, sizeof(p), NULL, 0, true);
		if(s < sizeof(p.header)){
			continue; // (NPM's doesn't wait)
		}
		if(from.id != devmgr_get_cap().id){
			if(from.id == net_cap.id){
				handle_net_message(&p, s);
			}
			continue;
		}
		if(s == sizeof(p.device) && p.header.type == DEVMGR_DRIVER_FIND_DEVICE){
			device_found(&p.device);
		}else if(s == sizeof(p.info) && p.header.type == DEVMGR_DEVICE_GET_INFO){
			got_info(&p.info);
		}else if(s == sizeof(p.engine) && p.header.type == DEVMGR_DRIVER_ENGINE_CONNECT){
			engine_connected(p.engine.cap);
		}else{
			printf("E1000: not handling 0x%x atm\n", p.header.type);
		}
	}
}
