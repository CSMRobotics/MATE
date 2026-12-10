#ifndef INC_REAL_MAIN_H_
#define INC_REAL_MAIN_H_


#ifdef __cplusplus
#include "throttleController.h"
extern "C"
{
	#include "dshot.h"
#endif

void setup();

int real_main();

#ifdef __cplusplus
}
#endif


#endif /* INC_REAL_MAIN_H_ */
