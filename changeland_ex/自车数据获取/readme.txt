cd carla_root\PythonAPI\examples

conda activate opencda

启动UE
python start_recording.py -n 0 开始记录，n后变量为随机生成的车辆数，ctrl+C退出
python show_recorder_file_info.py -a -f D:\CarlaDReyeVR\carla\Unreal\CarlaUE4\Saved\test1.log > D:\CarlaDReyeVR\carla\Unreal\CarlaUE4\Saved\recorder.txt 将生成的log文件转换为可读txt此步骤要保证虚幻在运行

生成行驶数据
cd DReyeVR-parser-main
python example.py --file D:\CarlaDReyeVR\carla\Unreal\CarlaUE4\Saved\recorder.txt example文件我已修改，可以生成csv

回看录像
python start_replaying.py -f test1.log 每次观看需要重新启动UE，然后弹出即可多角度观察此车