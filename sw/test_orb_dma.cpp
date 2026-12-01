#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace {
constexpr unsigned QUERY_COUNT = 1024;
constexpr unsigned DMA_BASE = 0x40420000;
constexpr unsigned GPIO_BASE = 0x41220000;
constexpr unsigned RESULT_BASE = 0x1E800000;
constexpr unsigned RESULT_SIZE = 4096;
constexpr unsigned RECORD_SIZE = 20;
constexpr std::array<const char *, 8> TEMPLATE_NAMES = {
    "borreholm", "dory", "hals", "Kridt", "livoe", "lundoe", "testcenter", "ThatPlaceYouKnow"
};

struct Match {
    std::uint32_t x, y, template_id, distance, descriptor_index;
};

std::vector<cv::Point> read_query_points()
{
    std::ifstream input("data/nordjylland_pt.mem");
    std::vector<cv::Point> points;
    double x, y;
    while (points.size() < QUERY_COUNT && input >> x >> y)
        points.emplace_back(cvRound(x), cvRound(y));
    return points;
}

class DmaReceiver {
    int fd_ = -1;
    void *dma_map_ = MAP_FAILED;
    void *gpio_map_ = MAP_FAILED;
    void *result_map_ = MAP_FAILED;

    volatile std::uint32_t *dma() const
    {
        return static_cast<volatile std::uint32_t *>(dma_map_);
    }

    volatile std::uint32_t *gpio() const
    {
        return static_cast<volatile std::uint32_t *>(gpio_map_);
    }

    bool wait(unsigned reg, std::uint32_t mask, std::uint32_t value)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while ((dma()[reg] & mask) != value) {
            if ((reg == 0x34 / 4 && (dma()[reg] & 0x70)) ||
                std::chrono::steady_clock::now() >= deadline)
                return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return true;
    }

public:
    bool open()
    {
        fd_ = ::open("/dev/mem", O_RDWR | O_SYNC);
        if (fd_ < 0) return false;
        dma_map_ = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, DMA_BASE);
        gpio_map_ = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, GPIO_BASE);
        result_map_ = mmap(nullptr, RESULT_SIZE, PROT_READ | PROT_WRITE,
                           MAP_SHARED, fd_, RESULT_BASE);
        return dma_map_ != MAP_FAILED && gpio_map_ != MAP_FAILED && result_map_ != MAP_FAILED;
    }

    ~DmaReceiver()
    {
        if (gpio_map_ != MAP_FAILED) {
            gpio()[2] = 0;
            munmap(gpio_map_, 4096);
        }
        if (dma_map_ != MAP_FAILED) dma()[0x30 / 4] = 0;
        if (result_map_ != MAP_FAILED) munmap(result_map_, RESULT_SIZE);
        if (dma_map_ != MAP_FAILED) munmap(dma_map_, 4096);
        if (fd_ >= 0) close(fd_);
    }

    bool receive(unsigned index, cv::Point point, Match &match)
    {
        gpio()[2] = 0;
        gpio()[0] = (std::uint32_t(point.y) << 16) | std::uint32_t(point.x);
        gpio()[2] = index << 1;
        __sync_synchronize();

        dma()[0x30 / 4] = 4;
        if (!wait(0x30 / 4, 4, 0)) return false;
        dma()[0x34 / 4] = 0x7000;
        dma()[0x30 / 4] = 1;
        dma()[0x48 / 4] = RESULT_BASE;
        dma()[0x58 / 4] = RECORD_SIZE;
        __sync_synchronize();
        gpio()[2] = (index << 1) | 1;

        if (!wait(0x34 / 4, 0x1000, 0x1000)) return false;
        __sync_synchronize();
        const auto *words = static_cast<volatile std::uint32_t *>(result_map_);
        match = {words[0], words[1], words[2], words[3], words[4]};
        gpio()[2] = 0;
        dma()[0x30 / 4] = 0;
        return true;
    }
};

bool draw_matches(const cv::Mat &image, const std::vector<Match> &matches, cv::Mat &output)
{
    std::array<std::vector<cv::Point>, TEMPLATE_NAMES.size()> groups;
    for (const Match &match : matches) {
        if (match.template_id >= groups.size()) return false;
        if (match.distance <= 30)
            groups[match.template_id].emplace_back(int(match.x), int(match.y));
    }

    cv::cvtColor(image, output, cv::COLOR_GRAY2BGR);
    for (std::size_t id = 0; id < groups.size(); ++id) {
        const auto &points = groups[id];
        if (points.empty()) continue;

        cv::Point2f center(0, 0);
        for (const auto &point : points) center += cv::Point2f(point);
        center *= 1.0f / float(points.size());

        double mean = 0, variance = 0;
        for (const auto &point : points) {
            const cv::Point2f delta = cv::Point2f(point) - center;
            mean += cv::norm(delta);
            variance += delta.dot(delta);
        }
        mean /= double(points.size());
        if (points.size() > 1) variance /= 2.0 * double(points.size() - 1);
        const double limit = mean + 2.0 * std::sqrt(variance);

        std::vector<cv::Point> inliers;
        for (const auto &point : points) {
            if (cv::norm(cv::Point2f(point) - center) <= limit) {
                inliers.push_back(point);
                cv::circle(output, point, 4, cv::Scalar(0, 255, 0), 2);
            }
        }
        if (!inliers.empty()) {
            cv::circle(output, center, 10, cv::Scalar(255, 0, 0), 2);
            cv::rectangle(output, cv::boundingRect(inliers), cv::Scalar(0, 0, 255), 2);
        }
        std::cout << TEMPLATE_NAMES[id] << ": " << inliers.size()
                  << " matches; center=(" << center.x << ", " << center.y << ")\n";
    }
    return true;
}
} // namespace

int main()
{
    const cv::Mat image = cv::imread("assets/Nordjyland.png", cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        std::cerr << "Cannot load assets/Nordjyland.png\n";
        return 1;
    }

    const auto points = read_query_points();
    if (points.size() != QUERY_COUNT) {
        std::cerr << "Need 1024 rows in data/nordjylland_pt.mem\n";
        return 1;
    }

    DmaReceiver dma;
    if (!dma.open()) {
        std::cerr << "Cannot open or map DMA; check /dev/mem and the reserved buffer\n";
        return 1;
    }

    std::vector<Match> matches;
    for (unsigned i = 0; i < QUERY_COUNT; ++i) {
        Match match{};
        if (!dma.receive(i, points[i], match)) {
            std::cerr << "DMA failed at query " << i << '\n';
            return 1;
        }
        matches.push_back(match);
    }

    cv::Mat output;
    if (!draw_matches(image, matches, output) || !cv::imwrite("output_dma.png", output)) {
        std::cerr << "Could not draw or save output_dma.png\n";
        return 1;
    }
    std::cout << "Saved output_dma.png\n";
    return 0;
}
