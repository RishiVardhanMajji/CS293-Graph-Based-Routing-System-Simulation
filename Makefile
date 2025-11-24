SHELL := /bin/bash

CXX = g++
CXXFLAGS = -O3 -march=native -funroll-loops -ffast-math -std=c++20 -Wall -Wextra

# Include directories
INCLUDES = -I Phase-1 -I Phase-1/inc -I Phase-1/nlohmann

# Phase-1 sources ONLY
PH1_SRC = $(wildcard Phase-1/src/*.cpp) Phase-1/SampleDriver.cpp

# Phase-2 sources (do NOT include for phase1)
PH2_SRC = $(wildcard Phase-2/src/*.cpp)

# Phase-3 sources
PH3_SRC = $(wildcard Phase-3/src/*.cpp)

all: phase1 phase2 phase3

# ----------------------------------
# Build ONLY Phase-1
# ----------------------------------
phase1: $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o phase1 $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)

# ----------------------------------
# Build Phase-1 + Phase-2
# ----------------------------------
phase2: $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o phase2 $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)

# ----------------------------------
# Build Phase-1 + Phase-2 + Phase-3
# ----------------------------------
phase3: $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o phase3 $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)

# ----------------------------------
overall: $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o overall $(PH1_SRC) $(PH2_SRC) $(PH3_SRC)
clean:
	rm -f phase1 phase2 phase3 overall
