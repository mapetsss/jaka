#ifndef JAKA_DRIVER__EDG_TRANSPORT_HPP_
#define JAKA_DRIVER__EDG_TRANSPORT_HPP_
#include <cstdint>
#include <memory>
#include <string>
#include "jaka_driver/JAKAZuRobot.h"
namespace jaka_driver {
struct EdgFeedback {
    JointValue position{};
    JointValue velocity{};
    std::uint64_t timestamp_ns{0};
};
// Caller serializes every method with the driver's one SDK-session mutex.
// Separate interface lets Action tests emulate EDG without linking a real SDK.
class EdgTransport {
public:
    virtual ~EdgTransport() = default;
    virtual int begin(const std::string & client_ip) = 0;
    virtual int read(EdgFeedback & feedback) = 0;
    virtual int send(const JointValue & target) = 0;
    virtual int end() = 0;
};
std::shared_ptr<EdgTransport> make_edg_transport(JAKAZuRobot & robot);
}
#endif
