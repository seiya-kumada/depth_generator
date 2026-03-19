SRC=./src

SRCS = $(SRC)/main.cpp \
	$(SRC)/Message.cpp \
	$(SRC)/ObjectLoader.cpp \
	$(SRC)/Viewer.cpp \
	$(SRC)/common.cpp
	 
OBJSDIR = ./obj

EXE = ./exe/depth_generator

CFLAGS = -O3 -Wall -std=c++17 -Wno-unused-local-typedefs

LIBLIST = boost_program_options \
	boost_filesystem \
	boost_regex \
	boost_system \
    boost_unit_test_framework \
	opencv_features2d \
	opencv_highgui \
	opencv_imgproc \
	opencv_core \
	opencv_imgcodecs \
	stdc++ \
	assimp \
    OSMesa \
    GLdispatch \
	pcl_features \
	pcl_kdtree \
	pcl_visualization \
	pcl_common \
	pcl_filters \
	pcl_search \
    GLU \

LIBDIRLIST = /usr/local/opencv/build/lib \
	/usr/local/boost/lib \
    /usr/lib64
			
TESTLIST = 

DEFLIST = NDEBUG \
	MESSAGE_ON=0 \
	UNIT_TEST=0

INCLUDELIST = /usr/include/opencv4/ \
	/usr/include/boost\
	/usr/include/pcl-1.14 \
	/usr/include/eigen3/ \
    /usr/local/cpplinq/CppLinq

TESTS = $(patsubst %, -D%, $(TESTLIST))
INCLUDES = $(patsubst %, -I%, $(INCLUDELIST))
DEFS = $(patsubst %, -D%, $(DEFLIST))

OBJS = $(patsubst %.cpp, $(OBJSDIR)/%.o, $(SRCS))
LIBS = $(patsubst %, -l%, $(LIBLIST)) 
LIBDIR = $(patsubst %, -L%, $(LIBDIRLIST))

# make rules -----------------------------------------------------------

$(EXE): $(OBJS)
#	$(CXX) $(LIBDIR) $(LIBS) $(CFLAGS) -o $@ $^
	$(CXX) $(CFLAGS) -o $@ $^ $(LIBDIR) $(LIBS)  

$(OBJSDIR)/%.o: %.cpp
	$(CXX) $(INCLUDES) $(DEFS) $(TESTS) $(CFLAGS) -o $@ -c $<

# dependencies ---------------------------------------------------------

$(OBJSDIR)/common.o: $(SRC)/common.h

$(OBJSDIR)/$(SRC)/Viewer.o: $(SRC)/Viewer.h \
	$(SRC)/ClientStateCapability.h \
	$(SRC)/GeometryDescriptor.h

$(OBJSDIR)/$(SRC)/ObjectLoader.o: $(SRC)/ObjectLoader.h \
	$(SRC)/Message.h \
	$(SRC)/common.h

$(OBJSDIR)/$(SRC)/main.o: $(SRC)/ObjectLoader.h \
	$(SRC)/common.h \
	$(SRC)/Viewer.h \
	$(SRC)/RangeImageGeneratorParameters.h

$(OBJSDIR)/$(SRC)/Message.o: $(SRC)/Message.h

.PHONY: clean
clean:
	 $(RM) $(OBJS) $(EXE) 

load:
	./$(EXE) 
