import matplotlib.pyplot as plt
v1 = 10
v2 = 10
x1 = 245.85560607910156
x2 = 235.30331420898438
l1 = []
l2 = []
for i in range(100):
    
    l1.append(x1)
    x2 =( x1 + 0.6/0.2 * x2)/(1+0.6/0.2)
    x1 = x1 + v1*0.2
    l2.append(x2)
print(l2[0])
plt.plot(l1)
plt.plot(l2)
plt.show()
frontal_trajectory = -310.0296936035156
inter_gap = 0.6
delta_t = 0.25
ego_loc_x = -319.6070556640625
pos_x = (frontal_trajectory+
                             inter_gap / delta_t * ego_loc_x) / (
                                    1 + inter_gap / delta_t)
print(pos_x,(pos_x-ego_loc_x)/delta_t*3.6)

