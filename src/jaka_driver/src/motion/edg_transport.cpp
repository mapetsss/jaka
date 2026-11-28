#include "jaka_driver/edg_transport.hpp"
namespace jaka_driver {
#if defined(JAKA_HAS_EDG) && JAKA_HAS_EDG
class SdkEdgTransport final : public EdgTransport {
    JAKAZuRobot & robot_;
public:
    explicit SdkEdgTransport(JAKAZuRobot & robot) : robot_(robot) {}
    int begin(const std::string & ip) override { return robot_.edg_init(TRUE, ip.c_str(), 10020, 0); }
    int read(EdgFeedback & feedback) override {
        EDGState state{}; unsigned long detail[3]{};
        // In the selected 2.3.1 beta3 interface, get_stat drains/parses queued data;
        // stat_details only reads that parsed snapshot's timestamp. Keep this
        // order under the caller's session mutex. Comparing timestamps before
        // and after get_stat would mistake normal reception for a torn read.
        int ret = robot_.edg_get_stat(&state, 0);
        if (ret) return ret;
        ret = robot_.edg_stat_details(detail);
        if (ret) return ret;
        feedback.position = state.jointVal;
        for (int j = 0; j < 6; ++j) feedback.velocity.jVal[j] = state.jointVel.jVel[j];
        feedback.timestamp_ns = static_cast<std::uint64_t>(detail[0]) * 1000000000ULL + detail[1];
        return 0;
    }
    int send(const JointValue & target) override { return robot_.edg_servo_j(&target, MoveMode::ABS, 1, 0); }
    int end() override { return robot_.edg_init(FALSE, "0.0.0.0", 10020, 0); }
};
std::shared_ptr<EdgTransport> make_edg_transport(JAKAZuRobot & robot) {
    return std::make_shared<SdkEdgTransport>(robot);
}
#else
std::shared_ptr<EdgTransport> make_edg_transport(JAKAZuRobot &) { return {}; }
#endif
}
