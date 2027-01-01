# From the project root.  No renderer, GPU, PhysX or simulation libraries.
HERE := replay/r01/traffic
OUT ?= $(HERE)/build
CXX ?= g++
OPT ?= -O2
CPPFLAGS += -Iapex -Isetup/bridge -Icars
CXXFLAGS += -std=c++17 $(OPT) -pipe -ffp-contract=off -pthread -MMD -MP
MESH := $(addprefix $(OUT)/,emit.o model.o corners.o paint.o scene.o aero.o cockpit.o)
MOVE := $(addprefix $(OUT)/,pose.o scene.o bh_motion.o)

.PHONY: all pose
all: $(OUT)/emit $(OUT)/pose
pose: $(OUT)/pose

$(OUT)/emit: $(MESH)
	$(CXX) $^ -pthread -o $@
$(OUT)/pose: $(MOVE)
	$(CXX) $^ -pthread -o $@

vpath %.cpp $(HERE) cars apex
$(OUT)/%.o: %.cpp
	@mkdir -p $(OUT)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

-include $(sort $(MESH:.o=.d) $(MOVE:.o=.d))
