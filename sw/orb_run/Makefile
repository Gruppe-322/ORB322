# Byg på ZedBoard'et (det har g++ og OpenCV 4):
#   make               -> orb_run         (hele kæden, kør som root)
#   make test          -> test_attitude   (attitude-koden uden FPGA, kører også på en PC)
#
# Uden make:
#   g++ -O2 -Wall -Wextra -I/usr/include/opencv4 main.cpp fpga.cpp keypoints.cpp landmarks.cpp \
#       draw.cpp attitude.cpp templates.cpp -o orb_run \
#       -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d

CXX        ?= g++
CXXFLAGS   ?= -O2 -Wall -Wextra
OPENCV_INC ?= /usr/include/opencv4
LIBS        = -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d

# Det der kan køre uden FPGA
COMMON = keypoints.cpp landmarks.cpp draw.cpp attitude.cpp templates.cpp
HDR    = config.h templates.h fpga.h keypoints.h landmarks.h draw.h vec3.h attitude.h

orb_run: main.cpp fpga.cpp $(COMMON) $(HDR)
	$(CXX) $(CXXFLAGS) -I$(OPENCV_INC) main.cpp fpga.cpp $(COMMON) -o $@ $(LIBS)

test_attitude: test_attitude.cpp $(COMMON) $(HDR)
	$(CXX) $(CXXFLAGS) -I$(OPENCV_INC) test_attitude.cpp $(COMMON) -o $@ $(LIBS)

test: test_attitude
	./test_attitude

clean:
	rm -f orb_run test_attitude

.PHONY: test clean
