#ifndef __CD4051_H
#define __CD4051_H
#include "sys.h"

#define CDA 		PCout(4)   
#define CDB 		PBout(0)
#define CDC 		PCout(5)

void cd4051_init(void);
void cd4051_change_channal(int c);
void g4switch_init(void);
#endif
