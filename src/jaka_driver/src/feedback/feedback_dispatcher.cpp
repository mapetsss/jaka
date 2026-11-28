#include "jaka_driver/feedback_dispatcher.hpp"
#include "rclcpp/rclcpp.hpp"
namespace jaka_driver {
FeedbackDispatcher::FeedbackDispatcher(std::array<Work,3> work) {
  try {
    for(std::size_t i=0;i<lanes_.size();++i) {
      auto &lane=lanes_[i];
      lane.worker=std::thread([this,&lane,work=std::move(work[i])] {
        for(;;) {
          std::shared_ptr<const FeedbackEnvelope> sample;uint64_t overwritten;
          {
            std::unique_lock<std::mutex> lock(lane.mutex);
            lane.changed.wait(lock,[&]{return lane.closing || lane.safety_latest || lane.latest;});
            if(lane.closing && !lane.safety_latest && !lane.latest)return;
            sample=lane.safety_latest ? std::move(lane.safety_latest) : std::move(lane.latest);
            overwritten=lane.overwritten;
          }
          try {work(*sample,overwritten);}
          catch(const std::exception &e) {
            failed_.store(true);
            RCLCPP_ERROR(rclcpp::get_logger("feedback_dispatcher"),"worker failure: %s",e.what());
          }
        }
      });
    }
  } catch(...) {
    for(auto &lane:lanes_) {{std::lock_guard<std::mutex> lock(lane.mutex);lane.closing=true;}lane.changed.notify_all();}
    for(auto &lane:lanes_)if(lane.worker.joinable())lane.worker.join();
    throw;
  }
}
void FeedbackDispatcher::submit_safety(std::shared_ptr<const FeedbackEnvelope> sample) {
  auto &lane=lanes_[0];
  {std::lock_guard<std::mutex> lock(lane.mutex);if(lane.closing)return;
    if(lane.safety_latest){++lane.overwritten;overwritten_[0].store(lane.overwritten);}
    lane.safety_latest=std::move(sample);}
  lane.changed.notify_one();
}
void FeedbackDispatcher::submit(std::shared_ptr<const FeedbackEnvelope> sample) {
  for(std::size_t i=0;i<lanes_.size();++i) {
    auto &lane=lanes_[i];
    {std::lock_guard<std::mutex> lock(lane.mutex);if(lane.closing)continue;
      if(lane.latest){++lane.overwritten;overwritten_[i].store(lane.overwritten);}
      lane.latest=sample;}
    lane.changed.notify_one();
  }
}
FeedbackDispatcher::~FeedbackDispatcher() {
  for(auto &lane:lanes_){{std::lock_guard<std::mutex> lock(lane.mutex);lane.closing=true;}lane.changed.notify_all();}
  for(auto &lane:lanes_)if(lane.worker.joinable())lane.worker.join();
}
}
