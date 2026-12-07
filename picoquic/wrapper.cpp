#include "ftrl.h"
#include "wrapper.h"
#include "globals.h"
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <tuple>
#include <utility>

/* Exponential-histogram bucket for ADWIN2 (growth factor kappa = 2). */
struct Bucket {
    int capacity;
    double sum;

    explicit Bucket(double value)
        : capacity(1), sum(value) {}

    Bucket(int cap, double s)
        : capacity(cap), sum(s) {}
};

static constexpr size_t WRR_QUEUE_BATCH_SIZE = 1000;
static constexpr double ADWIN2_DELTA = 0.3;

static std::unique_ptr<FTRL> FTRL_instance;
static std::queue<std::pair<double, int>> lossQueue;
static std::queue<std::pair<int, int>> actionQueue;
static std::queue<std::tuple<int, uint64_t, int, uint64_t>> ACKQueue;
static std::queue<std::pair<uint64_t, uint64_t>> BWQueue;
static std::deque<Bucket> buckets;

static int current_processing_timestep0 = 1;
static int current_processing_timestep1 = 1;
static int starting_check = 1;

static std::mutex FTRLMutex;
static std::condition_variable ACKCondition;
static std::condition_variable BWCondition;
static std::condition_variable queueCondition;
static std::condition_variable actionCondition;

static std::atomic<bool> processingACK{false};
static std::atomic<bool> processingBW{false};
static std::atomic<bool> processingLoss{false};
static std::atomic<bool> processingAction{false};
static std::thread lossProcessingThread;
static std::thread actionProcessingThread;
static std::thread ACKProcessingThread;
static std::thread BWProcessingThread;

static void discardOldBuckets(int capacityToDiscard) {
    int discardedCapacity = 0;

    while (!buckets.empty() && discardedCapacity < capacityToDiscard) {
        discardedCapacity += buckets.front().capacity;
        buckets.pop_front();
    }
}

static bool testForChange(double recentMean, double olderMean, int recentCapacity, int olderCapacity, int totalCapacity) {
    double m = (1.0 / recentCapacity) + (1.0 / olderCapacity);
    double delta_m = ADWIN2_DELTA / totalCapacity;
    double epsilon = std::sqrt((0.5 * m) * std::log(4.0 / delta_m));

    return std::fabs(recentMean - olderMean) > epsilon;
}

/* Scan exponential-histogram splits and trigger FTRL reset on significant shift. */
static void checkForChange() {
    double totalSum = 0.0;
    int totalCapacity = 0;

    for (const auto& bucket : buckets) {
        totalSum += bucket.sum;
        totalCapacity += bucket.capacity;
    }

    double recentSum = 0.0;
    int recentCapacity = 0;

    for (int i = static_cast<int>(buckets.size()) - 1; i >= 0; --i) {
        recentSum += buckets[i].sum;
        recentCapacity += buckets[i].capacity;

        int olderCapacity = totalCapacity - recentCapacity;
        double olderSum = totalSum - recentSum;

        if (olderCapacity > 0) {
            double recentMean = recentSum / recentCapacity;
            double olderMean = olderSum / olderCapacity;

            if (testForChange(recentMean, olderMean, recentCapacity, olderCapacity, totalCapacity)) {
                discardOldBuckets(olderCapacity);
                FTRL_instance->reset_t = 1;
                if ((olderMean <= 0.5 && recentMean > 0.5) || (olderMean > 0.5 && recentMean <= 0.5)) {
                    FTRL_instance->sum_g = 0;
                    FTRL_instance->sum_g_without_lr = 0;
                }
                break;
            }
        }
    }
}

static void mergeLastTwoBuckets(int currentIndex) {
    Bucket& last = buckets[currentIndex];
    Bucket& second_last = buckets[currentIndex - 1];

    buckets[currentIndex - 1] = Bucket(last.capacity + second_last.capacity, last.sum + second_last.sum);
    buckets.pop_back();
}

static void reorganizeBuckets() {
    int currentIndex = static_cast<int>(buckets.size()) - 1;

    while (currentIndex > 0) {
        if (buckets[currentIndex].capacity == buckets[currentIndex - 1].capacity) {
            mergeLastTwoBuckets(currentIndex);
            currentIndex--;
        } else {
            break;
        }
    }
}

static void addDataPoint(double value) {
    buckets.push_back(Bucket(value));
    reorganizeBuckets();
    checkForChange();
}

static void pruneCompletedPackets(std::map<uint64_t, std::tuple<int, double, bool, uint64_t>>& packetMap, int minActiveTimestep) {
    for (auto it = packetMap.begin(); it != packetMap.end(); ) {
        if (std::get<0>(it->second) < minActiveTimestep && std::get<2>(it->second)) {
            it = packetMap.erase(it);
        } else {
            ++it;
        }
    }
}

static void processBW() {
    while (processingBW) {
        std::unique_lock<std::mutex> lock(FTRLMutex);
        BWCondition.wait(lock, [] { return !BWQueue.empty() || !processingBW; });

        while (!BWQueue.empty() && FTRL_instance) {
            auto BW_info = BWQueue.front();
            BWQueue.pop();
            double bw0 = static_cast<double>(BW_info.first);
            double bw1 = static_cast<double>(BW_info.second);
            if (bw0 + bw1 <= 0.0) {
                continue;
            }
            double p0_ratio = bw0 / (bw0 + bw1);
            addDataPoint(p0_ratio);
        }
    }
}

static void processLoss() {
    while (processingLoss) {
        std::unique_lock<std::mutex> lock(FTRLMutex);
        queueCondition.wait(lock, [] { return !lossQueue.empty() || !processingLoss; });

        while (!lossQueue.empty() && FTRL_instance) {
            auto loss_info = lossQueue.front();
            lossQueue.pop();
            FTRL_instance->update(loss_info.first, loss_info.second);
            actionCondition.notify_one();
        }
    }
}

static void processAction() {
    while (processingAction) {
        std::unique_lock<std::mutex> lock(FTRLMutex);
        actionCondition.wait(lock, [] { return actionQueue.size() < WRR_QUEUE_BATCH_SIZE || clearQueue || !processingAction; });
        if (!processingAction) {
            break;
        }

        if (clearQueue) {
            actionQueue = std::queue<std::pair<int, int>>();
            clearQueue = false;
        }

        while (actionQueue.size() < WRR_QUEUE_BATCH_SIZE && FTRL_instance) {
            actionQueue.push(FTRL_instance->drawAction());
        }
    }
}

static void processACK() {
    while (processingACK) {
        std::unique_lock<std::mutex> lock(FTRLMutex);
        ACKCondition.wait(lock, [] { return !ACKQueue.empty() || !processingACK; });

        while (!ACKQueue.empty() && FTRL_instance) {
            auto ack = ACKQueue.front();
            ACKQueue.pop();

            int path_id = std::get<0>(ack);
            uint64_t highestAckedPacket = std::get<1>(ack);
            int range = std::get<2>(ack);
            uint64_t ack_received_time = std::get<3>(ack);

            if (range <= 0 || highestAckedPacket + 1 < static_cast<uint64_t>(range)) {
                continue;
            }

            auto& targetMap = (path_id == 0) ? FTRL_instance->packetNumbertoTimestepMap0 : FTRL_instance->packetNumbertoTimestepMap1;
            uint64_t startPacketNumber = highestAckedPacket - static_cast<uint64_t>(range) + 1;
            auto last_packet = targetMap.find(highestAckedPacket);
            if (last_packet == targetMap.end()) {
                continue;
            }

            uint64_t last_packet_sent_time = std::get<3>(last_packet->second);
            bool timestepCompleted = false;

            for (uint64_t p = startPacketNumber; p <= highestAckedPacket; ++p) {
                auto it = targetMap.find(p);
                if (it != targetMap.end() && !std::get<2>(it->second)) {
                    int timestep = std::get<0>(it->second);
                    uint64_t current_packet_sent_time = std::get<3>(it->second);

                    if (path_id == 0 && current_processing_timestep0 != timestep) {
                        auto tsIt = FTRL_instance->TimestepMap.find(current_processing_timestep0);
                        if (tsIt != FTRL_instance->TimestepMap.end()) {
                            std::get<1>(tsIt->second) = true;
                        }
                        current_processing_timestep0 = timestep;
                    }
                    if (path_id == 1 && current_processing_timestep1 != timestep) {
                        auto tsIt = FTRL_instance->TimestepMap.find(current_processing_timestep1);
                        if (tsIt != FTRL_instance->TimestepMap.end()) {
                            std::get<2>(tsIt->second) = true;
                        }
                        current_processing_timestep1 = timestep;
                    }

                    auto startIt = FTRL_instance->TimestepMap.find(starting_check);
                    if (startIt != FTRL_instance->TimestepMap.end()) {
                        auto& firstValue = startIt->second;
                        if (std::get<1>(firstValue) && std::get<2>(firstValue)) {
                            uint64_t bandwidth_high0 = std::get<4>(firstValue);
                            uint64_t bandwidth_high1 = std::get<5>(firstValue);
                            double bandwidth_sum = static_cast<double>(bandwidth_high0 + bandwidth_high1) / 1000.0;
                            uint64_t sent_start_time = std::get<0>(firstValue);
                            double acked_bytes = std::get<3>(firstValue);
                            double time_interval = static_cast<double>(ack_received_time - sent_start_time - last_packet_sent_time + current_packet_sent_time) / 1000.0;
                            double total_path_bytes = std::get<6>(firstValue) + std::get<7>(firstValue);

                            auto xtIt = FTRL_instance->XtAtTimeStep.find(starting_check);
                            double expected_distribution = (xtIt != FTRL_instance->XtAtTimeStep.end()) ? xtIt->second : 0.0;

                            if (time_interval > 0.0 && bandwidth_sum > 0.0 && total_path_bytes > 0.0) {
                                double throughput = acked_bytes / time_interval;
                                double actual_distribution = std::get<6>(firstValue) / total_path_bytes;
                                if (expected_distribution >= actual_distribution) {
                                    throughput = (expected_distribution > 0.0)
                                        ? (throughput * actual_distribution / expected_distribution)
                                        : 0.0;
                                } else {
                                    throughput = (expected_distribution < 1.0)
                                        ? (throughput * (1.0 - actual_distribution) / (1.0 - expected_distribution))
                                        : 0.0;
                                }

                                double Lx = std::pow(1.0 - (throughput / bandwidth_sum), 2);
                                if (throughput > bandwidth_sum) {
                                    Lx = 0.0;
                                }
                                lossQueue.push(std::make_pair(Lx, starting_check));
                                queueCondition.notify_one();
                            }

                            int finished_timestep = starting_check;
                            FTRL_instance->TimestepMap.erase(finished_timestep);
                            FTRL_instance->XtAtTimeStep.erase(finished_timestep);
                            starting_check++;
                            timestepCompleted = true;
                        }
                    }

                    double bytes = std::get<1>(it->second);
                    auto& timestepData = FTRL_instance->TimestepMap[timestep];
                    std::get<3>(timestepData) += bytes;
                    if (path_id == 0) {
                        std::get<6>(timestepData) += bytes;
                    } else if (path_id == 1) {
                        std::get<7>(timestepData) += bytes;
                    }
                    std::get<2>(it->second) = true;
                }
            }

            if (timestepCompleted) {
                pruneCompletedPackets(FTRL_instance->packetNumbertoTimestepMap0, starting_check);
                pruneCompletedPackets(FTRL_instance->packetNumbertoTimestepMap1, starting_check);
            }
        }
    }
}

extern "C" {

void FTRL_initialize(int numActions) {
    std::lock_guard<std::mutex> lock(FTRLMutex);
    if (!FTRL_instance) {
        FTRL_instance.reset(new FTRL(numActions));
        current_processing_timestep0 = 1;
        current_processing_timestep1 = 1;
        starting_check = 1;
        buckets.clear();
        processingLoss = true;
        processingAction = true;
        processingACK = true;
        processingBW = true;
        lossProcessingThread = std::thread(processLoss);
        actionProcessingThread = std::thread(processAction);
        ACKProcessingThread = std::thread(processACK);
        BWProcessingThread = std::thread(processBW);
    }
}

void FTRL_cleanup(void) {
    {
        std::lock_guard<std::mutex> lock(FTRLMutex);
        processingLoss = false;
        processingAction = false;
        processingACK = false;
        processingBW = false;
    }
    queueCondition.notify_all();
    actionCondition.notify_all();
    ACKCondition.notify_all();
    BWCondition.notify_all();

    if (lossProcessingThread.joinable()) {
        lossProcessingThread.join();
    }
    if (actionProcessingThread.joinable()) {
        actionProcessingThread.join();
    }
    if (ACKProcessingThread.joinable()) {
        ACKProcessingThread.join();
    }
    if (BWProcessingThread.joinable()) {
        BWProcessingThread.join();
    }

    std::lock_guard<std::mutex> lock(FTRLMutex);
    FTRL_instance.reset();
    lossQueue = std::queue<std::pair<double, int>>();
    actionQueue = std::queue<std::pair<int, int>>();
    ACKQueue = std::queue<std::tuple<int, uint64_t, int, uint64_t>>();
    BWQueue = std::queue<std::pair<uint64_t, uint64_t>>();
    buckets.clear();
}

void FTRL_passACK(int path_id, uint64_t highestAckedPacket, int range, uint64_t ack_received_time) {
    {
        std::lock_guard<std::mutex> lock(FTRLMutex);
        ACKQueue.push(std::make_tuple(path_id, highestAckedPacket, range, ack_received_time));
    }
    ACKCondition.notify_one();
}

void ADWIN2_passBW(uint64_t bw0, uint64_t bw1) {
    {
        std::lock_guard<std::mutex> lock(FTRLMutex);
        BWQueue.push(std::make_pair(bw0, bw1));
    }
    BWCondition.notify_one();
}

void FTRL_second_update(void) {
    {
        std::lock_guard<std::mutex> lock(FTRLMutex);
        if (FTRL_instance) {
            FTRL_instance->second_timestep_update();
        }
    }
    actionCondition.notify_one();
}

void FTRL_drawAction(ActionResult* result) {
    std::lock_guard<std::mutex> lock(FTRLMutex);
    if (!actionQueue.empty()) {
        std::pair<int, int> firstAction = actionQueue.front();
        int actionValue = firstAction.first;
        int actionTime = firstAction.second;
        int count = 0;

        while (!actionQueue.empty() && actionQueue.front().first == actionValue && actionQueue.front().second == actionTime) {
            count++;
            actionQueue.pop();
        }
        actionCondition.notify_one();

        result->value = actionValue;
        result->count = count;
        result->t = actionTime;
    } else if (FTRL_instance) {
        std::pair<int, int> action = FTRL_instance->drawAction();
        result->value = action.first;
        result->count = 1;
        result->t = action.second;
    } else {
        result->value = -1;
        result->count = 0;
        result->t = 0;
    }
}

void mapPacketNumberToCurrentTimeStep(int path_id, uint64_t packetNumber, int current_timestep, double bytes, uint64_t current_wall_time) {
    std::lock_guard<std::mutex> lock(FTRLMutex);
    if (FTRL_instance && (path_id == 0 || path_id == 1)) {
        auto& targetMap = (path_id == 0) ?
            FTRL_instance->packetNumbertoTimestepMap0 :
            FTRL_instance->packetNumbertoTimestepMap1;
        targetMap[packetNumber] = std::make_tuple(current_timestep, bytes, false, current_wall_time);
    }
}

void updateTimestep(int current_timestep, uint64_t start_time) {
    std::lock_guard<std::mutex> lock(FTRLMutex);
    if (FTRL_instance) {
        FTRL_instance->TimestepMap[current_timestep] = std::make_tuple(start_time, false, false, 0.0, 0, 0, 0.0, 0.0);
    }
}

void updateBandwidth(int current_timestep, int path_id, uint64_t bandwidth_high) {
    std::lock_guard<std::mutex> lock(FTRLMutex);
    if (FTRL_instance) {
        auto it = FTRL_instance->TimestepMap.find(current_timestep);
        if (it != FTRL_instance->TimestepMap.end()) {
            if (path_id == 0) {
                std::get<4>(it->second) = bandwidth_high;
            }
            if (path_id == 1) {
                std::get<5>(it->second) = bandwidth_high;
            }
        }
    }
}

}
