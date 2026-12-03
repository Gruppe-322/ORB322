/* draw.cpp - tegning af resultatet (kun til visning) */
#include "draw.h"
#include "templates.h"

#include <stdio.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

/* Navnet: sort tekst på en udfyldt bjælke i templatens farve, lige over boksen.
 * Er der ikke plads over boksen (øverst i billedet), lægges bjælken i boksens top. */
static void draw_label(cv::Mat &out, const cv::Rect &box, const char *name, const cv::Scalar &color)
{
    const double scale = 2.0;
    const int thickness = 4;
    int baseline = 0;
    cv::Size text = cv::getTextSize(name, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
    int bar_h = text.height + baseline + 20; /* 10 pixels luft over og under teksten */
    int bar_y = box.y - bar_h;               /* bjælkens top */
    if (bar_y < 0)
        bar_y = box.y;
    cv::rectangle(out, cv::Rect(box.x, bar_y, text.width + 20, bar_h), color, cv::FILLED);
    cv::putText(out, name, cv::Point(box.x + 10, bar_y + 10 + text.height),
                cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(0, 0, 0), thickness);
}

void draw_matches(const cv::Mat &img, const std::vector<Landmark> &landmarks, const char *path)
{
    cv::Mat out;
    cv::cvtColor(img, out, cv::COLOR_GRAY2BGR); /* 3 kanaler, så boksene kan have farve */

    for (const Landmark &lm : landmarks)
    {
        const TemplateInfo &t = TEMPLATES[lm.id];

        /* 1) Boksen har templatens størrelse og centreres på medianen af punkterne */
        cv::Rect box(lm.center.x - t.width / 2, lm.center.y - t.height / 2, t.width, t.height);
        box &= cv::Rect(0, 0, img.cols, img.rows); /* skær boksen til, så den er inde i billedet */

        /* 2) De matches der blev brugt, som små prikker (radius 8 bliver til 4 efter halvering) */
        for (const cv::Point &p : lm.kept)
            cv::circle(out, p, 8, t.color, cv::FILLED);

        cv::rectangle(out, box, t.color, 6);

        /* 3) Navnet */
        draw_label(out, box, t.name, t.color);
    }

    cv::Mat small;
    cv::resize(out, small, cv::Size(), 0.5, 0.5, cv::INTER_AREA); /* kun til visning */
    if (!cv::imwrite(path, small))
        printf("Kunne ikke gemme %s\n", path);
}
