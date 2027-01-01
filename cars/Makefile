# Invoke from the project root. Geometry builders are CPU-only; no OptiX,
# CUDA, renderer libraries, camera solver, or legacy output path is used.
CXX ?= g++
OUT ?= build/cars
OPT ?= -O2
CPPFLAGS += -Iapex -Isetup/bridge -Icars
CXXFLAGS += -std=c++17 $(OPT) -pipe -ffp-contract=off -pthread -MMD -MP
OBJ = $(addprefix $(OUT)/,emit.o model.o corners.o paint.o aero.o cockpit.o scene.o)

.PHONY: all
all: $(OUT)/emit

$(OUT)/emit: $(OBJ)
	$(CXX) $^ -pthread -o $@

$(OUT)/%.o: cars/%.cpp
	@mkdir -p $(OUT)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

$(OUT)/%.o: apex/%.cpp
	@mkdir -p $(OUT)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

-include $(OBJ:.o=.d)
