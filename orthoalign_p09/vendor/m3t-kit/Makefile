CXX ?= g++
DLR ?= 3DObjectTracking/M3T
OBJDIR ?= build
MODULES = common body camera renderer_geometry renderer normal_renderer basic_depth_renderer silhouette_renderer model region_model color_histograms modality region_modality link optimizer constraint soft_constraint
OBJS = $(addprefix $(OBJDIR)/,$(addsuffix .o,$(MODULES)))
INCS ?= -I/usr/include/eigen3 -I/usr/include/opencv4
LIBS ?= -lopencv_highgui -lopencv_calib3d -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -lglfw -lGLEW -lGL
FLAGS = -include map -include set -std=c++17 -O1 -DNDEBUG -fopenmp -I$(DLR)/include -I$(DLR)/third_party $(INCS)
$(OBJDIR)/replay: replay.cpp $(OBJS)
	$(CXX) $(FLAGS) $< $(OBJS) $(LIBS) -o $@
$(OBJDIR)/%.o: $(DLR)/src/%.cpp
	@mkdir -p $(OBJDIR)
	$(CXX) $(FLAGS) -c $< -o $@
