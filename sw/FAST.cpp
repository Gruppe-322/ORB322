/*
 * fast_test.cpp - KUN FAST-delen af ORB: find keypoints, sortér, gem som .txt
 *
 * Kompilér (PowerShell, MSYS2 UCRT64 GCC):
 *   g++ fast_test.cpp -o fast_test.exe -IC:/msys64/ucrt64/include/opencv4 -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d -lopencv_highgui
 *
 * Kør:
 *   .\fast_test.exe billede.png
 *
 * Output:
 *   fast_keypoints.txt   én linje pr. keypoint: x y score (raster-rækkefølge)
 *   fast_result.png      billedet med keypoints tegnet ind
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <opencv2/opencv.hpp>

/* --- Indstillinger ------------------------------------------------------ */
#define FAST_THR     20    /* FAST-tærskel: lavere = flere keypoints          */
#define USE_NMS      true  /* non-maximum suppression: kun det bedste hjørne  */
                           /* i hvert lille område beholdes                   */
#define MAX_KP       1000   /* behold kun de N bedste (0 = behold alle)        */
#define BORDER       31    /* fjern keypoints tættere end dette på kanten     */
                           /* (rBRIEF skal senere bruge et 31x31-udsnit)      */

/* Én række i vores resultat */
typedef struct {
    int   x;
    int   y;
    float score;
} keypoint_t;

/* Sammenligningsfunktion til qsort: raster-rækkefølge (y først, så x) */
static int cmp_raster(const void *a, const void *b)
{
    const keypoint_t *ka = (const keypoint_t *)a;
    const keypoint_t *kb = (const keypoint_t *)b;
    if (ka->y != kb->y) return ka->y - kb->y;
    return ka->x - kb->x;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        printf("Brug: %s billede.png\n", argv[0]);
        return 1;
    }

    /* 1. Indlæs billedet i gråtoner */
    cv::Mat img = cv::imread(argv[1], cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
        printf("Kunne ikke læse billedet: %s\n", argv[1]);
        return 1;
    }
    printf("Billede: %d x %d pixels\n", img.cols, img.rows);

    /* 2. FAST: find hjørner
     *    TYPE_9_16 = 16 pixels på en cirkel, mindst 9 i træk skal være
     *    lysere eller mørkere end centrum + tærskel.                       */
    std::vector<cv::KeyPoint> cv_kps;
    cv::FAST(img, cv_kps, FAST_THR, USE_NMS, cv::FastFeatureDetector::TYPE_9_16);
    printf("FAST fandt:             %d keypoints\n", (int)cv_kps.size());

    /* 3. Fjern keypoints for tæt på kanten */
    cv::KeyPointsFilter::runByImageBorder(cv_kps, img.size(), BORDER);
    printf("Efter kant-filter:      %d keypoints\n", (int)cv_kps.size());

    /* 4. Behold kun de MAX_KP med højest score */
    if (MAX_KP > 0) {
        cv::KeyPointsFilter::retainBest(cv_kps, MAX_KP);
        printf("Efter top-%d:          %d keypoints\n", MAX_KP, (int)cv_kps.size());
    }

    int n = (int)cv_kps.size();
    if (n == 0) return 0;

    /* 5. Kopiér over i vores egen simple struct-tabel
     *    kp.response er FAST-scoren: hvor stærkt hjørnet er               */
    keypoint_t *kps = (keypoint_t *)malloc(n * sizeof(keypoint_t));
    for (int i = 0; i < n; i++) {
        kps[i].x     = (int)lroundf(cv_kps[i].pt.x);
        kps[i].y     = (int)lroundf(cv_kps[i].pt.y);
        kps[i].score = cv_kps[i].response;
    }

    /* 6. Sortér i raster-rækkefølge - som FPGA'en vil se dem */
    qsort(kps, n, sizeof(keypoint_t), cmp_raster);

    /* 7. Gem som tekstfil: x y score */
    FILE *f = fopen("fast_keypoints.txt", "w");
    if (!f) {
        printf("Kunne ikke oprette fast_keypoints.txt\n");
        return 1;
    }
    for (int i = 0; i < n; i++)
        fprintf(f, "%d %d %.0f\n", kps[i].x, kps[i].y, kps[i].score);
    fclose(f);

    // /* 8. Udskriv de første 5 */
    // printf("\nFørste 5 keypoints (x, y, score):\n");
    // for (int i = 0; i < n && i < 5; i++)
    //     printf("  %4d %4d  %4.0f\n", kps[i].x, kps[i].y, kps[i].score);

    /* 9. Tegn keypoints som små cirkler */
    cv::Mat vis;
    cv::drawKeypoints(img, cv_kps, vis, cv::Scalar(0, 255, 0));
    cv::imwrite("fast_result.png", vis);
    printf("\nGemt: fast_keypoints.txt, fast_result.png\n");

    // cv::imshow("FAST keypoints (tryk en tast for at lukke)", vis);
    // cv::waitKey(0);

    free(kps);
    return 0;
}