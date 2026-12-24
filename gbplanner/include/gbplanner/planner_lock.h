#ifndef GBPLANNER_PLANNER_LOCK_H_
#define GBPLANNER_PLANNER_LOCK_H_

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

// The one lock that stands in for ROS 1's single spin thread.
//
// Under ROS 1 every callback of the planner node - planning, the D-GHOST
// queries, voxblox's cloud integration, odometry - ran on one thread, so none
// of them ever overlapped, and the only place one could run "inside" another
// was the ros::spinOnce() in runGlobalPlanner's three-second wait.
//
// The ROS 2 node spins several threads so that odometry, voxblox and the
// D-GHOST queries are not stuck behind a planning callback. What keeps them
// from racing is this lock: it is the TSDF layer's mutex, held exclusively for
// the whole of every planner and query callback. voxblox's integration takes
// the same mutex exclusively, so it lands between callbacks exactly as it did
// under ROS 1. runUnlocked() is the spinOnce(): the holder drops the lock for a
// while and everything that was queued runs.
//
// Reentrant per thread, because planner callbacks call into code (buildGraph,
// getHomingPath, ...) that also has to be safe when reached on its own.
//
// Taken in arrival order (a ticket lock in front of the mutex). ROS 1 served
// its callbacks from one FIFO queue, so a path request waited behind whatever
// was queued before it and then ran. std::shared_mutex makes no such promise:
// whoever releases it can take it straight back, and a stream of D-GHOST
// queries could keep a waiting planner callback out indefinitely. voxblox
// still locks the mutex directly, outside the queue; its integrations are
// short.
//
// On every acquisition the snapshot hooks run. They copy the latest odometry
// pose into the planner's own state, so the planner sees one pose per callback
// - frozen, as under ROS 1 - and odometry never writes a member the planner
// reads.
class PlannerLock {
 public:
  class Guard {
   public:
    Guard() = default;
    explicit Guard(PlannerLock* owner) : owner_(owner) {}
    Guard(Guard&& other) noexcept : owner_(std::exchange(other.owner_, nullptr)) {}
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
    Guard& operator=(Guard&&) = delete;
    ~Guard() {
      if (owner_) owner_->release();
    }

   private:
    PlannerLock* owner_ = nullptr;
  };

  void setMutex(std::shared_mutex* mutex) { mutex_ = mutex; }

  // Hooks run with the lock held and must not take it themselves.
  void addSnapshotHook(std::function<void()> hook) {
    hooks_.push_back(std::move(hook));
  }

  [[nodiscard]] Guard acquire() {
    if (heldByThisThread()) {
      ++depth_;
      return Guard(this);
    }
    lockInTurn();
    owner_.store(std::this_thread::get_id());
    depth_ = 1;
    snapshot();
    return Guard(this);
  }

  bool heldByThisThread() const {
    return owner_.load() == std::this_thread::get_id();
  }

  // Runs fn with the lock released and takes it back afterwards, with a fresh
  // pose snapshot. Called without the lock it just runs fn.
  template <typename F>
  void runUnlocked(F&& fn) {
    if (!heldByThisThread()) {
      fn();
      return;
    }
    const int depth = depth_;
    depth_ = 0;
    owner_.store(std::thread::id());
    mutex_->unlock();
    try {
      fn();
    } catch (...) {
      relock(depth);
      throw;
    }
    relock(depth);
  }

 private:
  void release() {
    if (--depth_ == 0) {
      owner_.store(std::thread::id());
      mutex_->unlock();
    }
  }

  void relock(int depth) {
    lockInTurn();
    owner_.store(std::this_thread::get_id());
    depth_ = depth;
    snapshot();
  }

  // Waits for this thread's ticket to come up, then takes the mutex. The
  // ticket is released once the mutex is held, so the next in line queues on
  // the mutex itself and gets it as soon as this holder lets go.
  void lockInTurn() {
    std::unique_lock<std::mutex> queue(queue_mutex_);
    const unsigned long ticket = next_ticket_++;
    queue_cv_.wait(queue, [&] { return now_serving_ == ticket; });
    queue.unlock();
    mutex_->lock();
    queue.lock();
    ++now_serving_;
    queue.unlock();
    queue_cv_.notify_all();
  }

  void snapshot() {
    for (auto& hook : hooks_) hook();
  }

  std::shared_mutex* mutex_ = nullptr;
  std::atomic<std::thread::id> owner_{};
  int depth_ = 0;  // Only touched by the owning thread.
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  unsigned long next_ticket_ = 0;
  unsigned long now_serving_ = 0;
  std::vector<std::function<void()>> hooks_;
};

// Helpers that create an entity in a given callback group with its callback
// run under the planner lock. Every planner callback goes through one of
// these; only odometry does not, because its whole job is to deliver a pose
// while a planning callback is holding the lock.
namespace planner_lock {

template <typename ServiceT, typename CallbackT>
typename rclcpp::Service<ServiceT>::SharedPtr createService(
    rclcpp::Node* node, PlannerLock& lock,
    const rclcpp::CallbackGroup::SharedPtr& group, const std::string& name,
    CallbackT callback) {
  return node->create_service<ServiceT>(
      name,
      [&lock, callback](
          const std::shared_ptr<typename ServiceT::Request> req,
          std::shared_ptr<typename ServiceT::Response> res) {
        auto guard = lock.acquire();
        callback(req, res);
      },
      rclcpp::ServicesQoS(), group);
}

template <typename MessageT, typename CallbackT>
typename rclcpp::Subscription<MessageT>::SharedPtr createSubscription(
    rclcpp::Node* node, PlannerLock& lock,
    const rclcpp::CallbackGroup::SharedPtr& group, const std::string& topic,
    const rclcpp::QoS& qos, CallbackT callback) {
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  return node->create_subscription<MessageT>(
      topic, qos,
      [&lock, callback](const MessageT& msg) {
        auto guard = lock.acquire();
        callback(msg);
      },
      options);
}

// On the node's clock, so it follows sim time like ROS 1's createTimer: a wall
// timer fires more often per simulated second whenever the real-time factor
// drops below 1.
template <typename DurationT, typename CallbackT>
rclcpp::TimerBase::SharedPtr createTimer(
    rclcpp::Node* node, PlannerLock& lock,
    const rclcpp::CallbackGroup::SharedPtr& group, DurationT period,
    CallbackT callback) {
  return node->create_timer(
      period,
      [&lock, callback]() {
        auto guard = lock.acquire();
        callback();
      },
      group);
}

}  // namespace planner_lock

#endif  // GBPLANNER_PLANNER_LOCK_H_
