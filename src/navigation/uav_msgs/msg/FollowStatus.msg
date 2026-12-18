# 10 Hz 车桥健康与随动回执
std_msgs/Header header
bool feed_ready              # 车姿与轮速新鲜且可配对
bool active                  # 当前正在执行相对随动
string lease_id              # 未激活时为空
string why                   # 未就绪或上次退出原因
