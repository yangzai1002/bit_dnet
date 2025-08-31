//
// Created by hou on 22-5-28.
//

#include "transfer.h"

int main(){
    transfer t;
    for(int i=0;i<10;i+=1){
        for(int j=0;j<10;j+=1){
            for(int a=0;a<359;a+=30) {
                auto p2 = t.ComputeBodyRelativeCoorAccordintCoordiateDiffToUGVCenter(i,j,a);
                auto p3 = t.tranfersUGVCenter2UTM(p2.x-1500,p2.y-1000,a);
                std::cout<<"a:"<<a<<"  ij: ("<<i<<","<<j<<")  "
                        <<"p3: ("<<p3.x<<","<<p3.y<<")"<<"\n";
            }
        }
    }

}