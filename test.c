#include "log.h"
#include "clock.h"

void app_main_test(){
	for(; ;){
		LOG("HI");
	  WaitMs(1000);
	}
}