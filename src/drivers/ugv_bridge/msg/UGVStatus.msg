# 板端常驻 ugv_bridge 健康与车端状态汇总（默认 2 Hz 发布，类比 /mavros/state）
Header header

bool ws_connected          # 与 M65 rosbridge WebSocket 是否连通
bool ugv_alive             # 车端 ugv 运动节点是否在线（近期收到 /ugv/pose、/ugv/odom 或 /ugv/state）
bool pose_fresh            # /ugv/pose 是否在 bridge.stale_s 内更新
bool odom_fresh            # /ugv/odom 是否在 bridge.stale_s 内更新
bool location_ok           # /location_status (3/13) 与 /androidmsg_locationstatus (10) 综合有效
bool has_location_status   # 本次连接是否至少收到一路定位状态

string map_id              # 来自 /current_floormap 的 mapId（断线清空）
string map_name            # 来自 /current_floormap 的 mapName
string floor_id            # 来自 /current_floormap 的 floorId
int16 map_status           # 来自 /androidmsg_mapstatus（未收到为 -1）
bool has_map_status

float32 pose_age_s         # 距最近一帧 /ugv/pose 的秒数（无数据时 NaN）
float32 odom_age_s         # 距最近一帧 /ugv/odom 的秒数（无数据时 NaN）
uint32 connection_gen      # 连接代次，每次重连递增，供下游识别断线重连
string why                 # 不可用或降级原因（中文简要说明；全部正常时为空）
