# Build on the ZedBoard (it has g++ and OpenCV 4):
#   make
# Run as root:
#   ./orb_hdmi picture.png

CXX        ?= g++
CXXFLAGS   ?= -O2 -std=c++14 -Wall -Wextra
OPENCV_INC ?= /usr/include/opencv4
LIBS        = -lopencv_imgcodecs -lopencv_imgproc -lopencv_features2d -lopencv_core

SRC = main.cpp ofast.cpp orb.cpp screen.cpp hdmi.cpp
HDR = config.h orb.h screen.h hdmi.h

orb_hdmi: $(SRC) $(HDR)
	$(CXX) $(CXXFLAGS) -I$(OPENCV_INC) $(SRC) -o $@ $(LIBS)

clean:
	rm -f orb_hdmi

.PHONY: clean
