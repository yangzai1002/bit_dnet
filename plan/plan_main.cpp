#include "plan_module.h"

#include <signal.h>
#include <dnet.h>

using namespace std;

int main() 
{    
	/************************************************************************************************/
	printf("The local planning module started!\n");    
	
	planModule module; //dnet_thread_t 的子类
	
	// std::cout << "\033[0;31mmain\033[0m\n";
    module.start(2);
    //printf("4444444444444444444444\n");	
    while(1)
	{
		dnet_msleepx(100);	
	}	
	module.stop();
	return 0;    
}


 

