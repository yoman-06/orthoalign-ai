CXX ?= g++
OPENCV := $(shell pkg-config --cflags --libs opencv4)
.PHONY: native
native: build/raster.so build/replay build/ik_preview
	$(MAKE) -C vendor/m3t-kit OBJDIR=../../build/native
	cp build/native/replay build/refine
build:
	mkdir -p build
build/raster.so: geometry/raster.cpp | build
	$(CXX) -std=c++17 -fPIC -shared -O3 $< -o $@
build/replay: m3t/replay.cpp | build
	$(CXX) -std=c++17 -O1 -DM4_WITH_GL=1 -I/usr/include/eigen3 $< $(OPENCV) -lglfw -lGLEW -lGL -o $@
build/ik_preview: tools/ik_preview.cpp firmware/Test_6DOF_P09/Geometrie.h | build
	$(CXX) -std=c++17 -O1 $< -o $@
