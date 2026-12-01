#include "PreparedData.h"
#include "ecm/Ecm.h"
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace ecm
{
struct MapCache::Impl
{
    struct Job
    {
        std::vector<double> weights;
        std::promise<Result> promise;
    };
    PreparedScene prepared;
    mutable std::mutex mutex;
    std::condition_variable wake;
    std::map<std::vector<uint8_t>, Future> variants;
    std::deque<Job> jobs;
    bool stopping = false;
    std::thread worker;

    explicit Impl(PreparedScene scene) : prepared(std::move(scene))
    {
        if (!prepared)
            throw std::invalid_argument("MapCache requires a prepared scene.");
        worker = std::thread([this] {
            for (;;)
            {
                Job job;
                {
                    std::unique_lock<std::mutex> lock(mutex);
                    wake.wait(lock, [&] { return stopping || !jobs.empty(); });
                    if (stopping)
                        return;
                    job = std::move(jobs.front());
                    jobs.pop_front();
                }
                try
                {
                    job.promise.set_value(std::make_shared<const Map>(build(prepared, job.weights)));
                }
                catch (...)
                {
                    job.promise.set_exception(std::current_exception());
                }
            }
        });
    }
    ~Impl()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
            jobs.clear(); // queued futures receive broken_promise; no obsolete builds are started
        }
        wake.notify_one();
        worker.join();
    }
};

MapCache::MapCache(PreparedScene scene) : impl_(std::make_unique<Impl>(std::move(scene)))
{
}
MapCache::~MapCache() = default;

MapCache::Future MapCache::request(const std::vector<double> &areaWeights)
{
    const auto key = detail::permissionKey(impl_->prepared, areaWeights);
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto found = impl_->variants.find(key);
    if (found != impl_->variants.end())
        return found->second;
    Impl::Job job;
    job.weights.reserve(key.size());
    for (const auto forbidden : key)
        job.weights.push_back(forbidden ? -1.0 : 1.0);
    auto future = job.promise.get_future().share();
    // Queue first, then publish. If map allocation fails, roll back the unstarted job.
    impl_->jobs.push_back(std::move(job));
    try
    {
        impl_->variants.emplace(key, future);
    }
    catch (...)
    {
        impl_->jobs.pop_back();
        throw;
    }
    impl_->wake.notify_one();
    return future;
}

const PreparedScene &MapCache::scene() const
{
    return impl_->prepared;
}
std::size_t MapCache::size() const
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->variants.size();
}
} // namespace ecm
