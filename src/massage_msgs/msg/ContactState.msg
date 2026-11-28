std_msgs/Header header
massage_msgs/ContactPoint[] contacts
# 接触成立须同时满足指定工具与目标配对、法向力达到阈值两个条件。
bool in_contact
bool over_force
bool impact
bool unexpected_contact
float64 normal_force
float64 force_rate
# 仅在状态发生变化时报告事件：CONTACT_STARTED、CONTACT_ENDED、OVER_FORCE、IMPACT、
# UNEXPECTED_CONTACT，以及对应的 *_CLEARED 事件。
string[] events
