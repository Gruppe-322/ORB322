// main.cpp - the whole ORB chain on the ZedBoard, with the result on HDMI.
//
//   Processor:  picture -> FAST -> oFAST angle -> keypoint words in DDR
//   FPGA:       patch reader + rBRIEF -> descriptors in DDR  (-> matcher, later)
//   Processor:  reads the matches, draws them, puts the result on the screen
//
// Run as root, with the ORB + hdmi_out bitstream loaded:
//   ./orb_hdmi picture.png                 one picture
//   ./orb_hdmi a.png b.png c.png           several, one after the other
//   ./orb_hdmi --save picture.png          also save fpga_words.txt (and matches.txt)
//   ./orb_hdmi --no-hdmi picture.png       without the screen
//   ./orb_hdmi --stop                      stop the HDMI output (before loading
//                                          another bitstream)
//
// Addresses and settings: config.h. When the matcher is ready, set
// MATCHES_AVAILABLE and the MATCH_ values there (and run_matcher() in orb.cpp
// if the matcher has to be started by the processor).
#include "config.h"
#include "hdmi.h"
#include "orb.h"
#include "screen.h"

#include <opencv2/imgcodecs.hpp>   // cv::imread

#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

namespace {

// Milliseconds since the program started (for the timing printout).
double now_ms()
{
    static const auto start = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

std::string ms_text(const char *label, double ms)
{
    char b[64];
    std::snprintf(b, sizeof b, "%s %.0f ms", label, ms);
    return b;
}

void save_words(const char *path, const std::vector<uint32_t> &words)
{
    FILE *f = std::fopen(path, "w");
    if (!f) { std::fprintf(stderr, "cannot write %s\n", path); return; }
    for (uint32_t w : words) std::fprintf(f, "%08x\n", w);   // same format as golden_fpga_words.txt
    std::fclose(f);
}

void save_matches(const char *path, const std::vector<orb::Match> &matches)
{
    FILE *f = std::fopen(path, "w");
    if (!f) { std::fprintf(stderr, "cannot write %s\n", path); return; }
    for (const orb::Match &m : matches) std::fprintf(f, "%d %d %d\n", m.x, m.y, m.template_id);
    std::fclose(f);
}

int usage(const char *prog)
{
    std::fprintf(stderr,
                 "usage: %s [--save] [--no-hdmi] picture.png [more.png ...]\n"
                 "       %s --stop      stop the HDMI output\n", prog, prog);
    return 2;
}

}  // namespace

int main(int argc, char **argv)
{
    bool use_hdmi = true, save = false;
    std::vector<std::string> pictures;
    for (int i = 1; i < argc; i++) {
        if (!std::strcmp(argv[i], "--stop")) {
            try {
                hdmi::Display display;
                display.stop();
                std::printf("HDMI output stopped.\n");
                return 0;
            } catch (const std::exception &e) {
                std::fprintf(stderr, "error: %s\n", e.what());
                return 1;
            }
        }
        if (!std::strcmp(argv[i], "--no-hdmi")) use_hdmi = false;
        else if (!std::strcmp(argv[i], "--save")) save = true;
        else if (argv[i][0] == '-') return usage(argv[0]);
        else pictures.push_back(argv[i]);
    }
    if (pictures.empty()) return usage(argv[0]);

    try {
        // ---- Once: HDMI on, FPGA memory mapped -------------------------------
        std::unique_ptr<hdmi::Display> display;
        if (use_hdmi) {
            display.reset(new hdmi::Display());   // checks the FPGA, maps memory
            display->clear();                     // black screen
            display->start();                     // VDMA reads the frame buffer 60 times/s
            display->setup_chip();                // ADV7511 HDMI chip
            display->print_chip_status();
        }
        orb::Hardware hw;

        // ---- Per picture ------------------------------------------------------
        for (const std::string &path : pictures) {
            std::printf("\n%s\n", path.c_str());
            const double t0 = now_ms();

            // 1. Load as 8-bit gray. The FPGA is built for exactly 4056 x 3040.
            cv::Mat gray = cv::imread(path, cv::IMREAD_GRAYSCALE);
            if (gray.empty()) { std::fprintf(stderr, "  cannot read the picture, skipped\n"); continue; }
            if (gray.cols != cfg::IMG_WIDTH || gray.rows != cfg::IMG_HEIGHT) {
                std::fprintf(stderr, "  picture is %d x %d, must be %d x %d, skipped\n",
                             gray.cols, gray.rows, cfg::IMG_WIDTH, cfg::IMG_HEIGHT);
                continue;
            }
            const double t1 = now_ms();

            // 2. Picture into DDR, where the FPGA's patch reader reads it.
            hw.write_picture(gray);
            const double t2 = now_ms();

            // 3. FAST + oFAST angle on the processor, keypoint words into DDR.
            std::vector<orb::Keypoint> keypoints = orb::detect_keypoints(gray);
            const int n_kp = hw.write_keypoints(keypoints);
            keypoints.resize(std::size_t(n_kp));
            const double t3 = now_ms();

            // 4. rBRIEF in the FPGA (through the AXI DMA).
            hw.run_rbrief(n_kp);
            const double t4 = now_ms();

            // 5. Matches (when the matcher exists, see config.h).
            std::vector<orb::Match> matches;
            if (cfg::MATCHES_AVAILABLE) {
                hw.run_matcher();
                matches = hw.read_matches();
            }
            const double t5 = now_ms();

            int valid = 0, errors = 0;
            for (const orb::Match &m : matches) {
                if (m.template_id >= 1 && m.template_id <= cfg::N_TEMPLATES) valid++;
                else if (m.template_id > cfg::N_TEMPLATES) errors++;
            }

            if (save) {
                save_words("fpga_words.txt", hw.read_descriptors(n_kp));
                if (cfg::MATCHES_AVAILABLE) save_matches("matches.txt", matches);
            }

            // 6. Screen: draw in normal memory, then copy to the frame buffer in one go.
            double t6 = t5;
            if (display) {
                screen::InfoLines info = {
                    "Keypoints " + std::to_string(n_kp),
                    cfg::MATCHES_AVAILABLE ? "Matches " + std::to_string(valid) : "No matcher yet",
                    ms_text("FAST+angle", t3 - t2),
                    ms_text("rBRIEF", t4 - t3),
                };
                if (errors) info.push_back("Errors " + std::to_string(errors));
                // Without matches, the keypoints are shown as dots instead.
                const std::vector<orb::Keypoint> no_dots;
                cv::Mat bgr = screen::make(gray, cfg::MATCHES_AVAILABLE ? no_dots : keypoints, matches, info);
                display->write_frame(screen::to_gbr0(bgr).data);
                t6 = now_ms();
            }

            std::printf("  keypoints %d", n_kp);
            if (cfg::MATCHES_AVAILABLE) std::printf(", matches %d, error codes %d", valid, errors);
            std::printf("\n  load %.0f ms | picture to DDR %.0f ms | FAST+angle %.0f ms | rBRIEF %.0f ms"
                        " | matcher %.0f ms | screen %.0f ms\n",
                        t1 - t0, t2 - t1, t3 - t2, t4 - t3, t5 - t4, t6 - t5);
            if (save) std::printf("  saved fpga_words.txt%s\n", cfg::MATCHES_AVAILABLE ? ", matches.txt" : "");
        }

        if (display) std::printf("\nThe last picture stays on the screen after this program ends.\n");
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
