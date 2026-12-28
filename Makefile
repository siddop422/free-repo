CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O3 -Wall -Wextra -Wpedantic -DNDEBUG
TARGET   := bomb_gen
VIEWER   := bomb_viewer

CORE_SRC := src/bomb_model.cpp src/main.cpp
VIEW_SRC := src/bomb_model.cpp src/viewer_gl.cpp

.PHONY: all run viewer clean

all: $(TARGET)

$(TARGET): $(CORE_SRC) src/math3d.hpp src/mesh.hpp src/bomb_model.hpp src/exporters.hpp
	$(CXX) $(CXXFLAGS) -Isrc $(CORE_SRC) -o $(TARGET)

run: $(TARGET)
	mkdir -p assets
	./$(TARGET) --lod 0 --all-lods --out assets --benchmark

# Optional interactive OpenGL viewer (requires libglfw3-dev & OpenGL)
viewer: $(VIEW_SRC)
	$(CXX) $(CXXFLAGS) -Isrc $(VIEW_SRC) -o $(VIEWER) -lglfw -lGL

clean:
	rm -f $(TARGET) $(VIEWER)
