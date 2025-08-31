## TODO
1. 有一个模块没有订阅active心跳
2. msg中MissionPath数组大小不定
3. Ins包中区号没有赋值，还有一些量没有赋值,gps_valid time_valid Yaw_valid speed_valid都没有赋值
4. 接收和发送ins的地方，addr要更改成正确的地址
5. 合并X86 ARM架构,完善心跳信号

## Note
修改某个message，注意bind的地址和接收（switch）使用的类型要一致
dnet_msg_t 设置为class member

## usage

1. 在bit_net目录下新建build文件夹
2. cmake .. && make -j4
3. 更改根目录下的CMakeLists.txt中`ALL_PROJECT_TOPLEVEL_PATH`为自己的路径

