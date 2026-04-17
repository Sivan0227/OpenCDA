import carla
client = carla.Client('localhost', 2000)
print(client.get_available_maps())

import carla

client = carla.Client('localhost', 2000)
client.set_timeout(10.0)

print(client.get_available_maps())   # 看有没有 Town06
client.load_world('Town06')          # 切图