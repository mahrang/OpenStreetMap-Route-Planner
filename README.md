# OpenStreetMap Route Planner

A route planner that plots the shortest path between 2 points on a map using using real map data from the [OpenStreetMap](https://www.openstreetmap.org) project and A* search algorithm.

A path rendered between two points on a map:
<br>
<img width="400" height="428" alt="Pasted Graphic" src="https://github.com/user-attachments/assets/1052fcd9-c347-4a24-b802-6c5037814f59" />

<img src="map.png" width="600" height="450" />
<br>
<br>
From points (20,10) -> (80,95), distance = 842.298 m:
<br>
<img width="403" height="403" alt="(20,10) -  (80,95), d = 842 298 m" src="https://github.com/user-attachments/assets/bc5796b9-c245-4c3f-8bf7-1caca9a7e263" />
<br>
<br>
<br>
From points (0,0) -> (100,100), distance = 1132.96 m:
<br>
<img width="402" height="404" alt="(0,0) -  (100,100), d = 1132 96 m" src="https://github.com/user-attachments/assets/6ba61c4b-1a87-43bb-bb57-3d9a49b4eb7e" />
<br>
<br>
<br>
From points (5,50) -> (10,40), distance = 105.173 m:
<br>
<img width="402" height="403" alt="(5,50) -  (10,40), d = 105 173 m" src="https://github.com/user-attachments/assets/f32920c7-ea8f-46b0-a0d9-dc711e74bfbf" />


## Dependencies for Running Locally
* cmake >= 3.11.3
  * All OSes: [click here for installation instructions](https://cmake.org/install/)
* make >= 4.1 (Linux, Mac), 3.81 (Windows)
  * Linux: make is installed by default on most Linux distros
  * Mac: [install Xcode command line tools to get make](https://developer.apple.com/xcode/features/)
  * Windows: [Click here for installation instructions](http://gnuwin32.sourceforge.net/packages/make.htm)
* gcc/g++ >= 7.4.0
  * Linux: gcc / g++ is installed by default on most Linux distros
  * Mac: same instructions as make - [install Xcode command line tools](https://developer.apple.com/xcode/features/)
  * Windows: recommend using [MinGW](http://www.mingw.org/)
* IO2D
  * Installation instructions for all operating systems can be found [here](https://github.com/cpp-io2d/P0267_RefImpl/blob/master/BUILDING.md)
  * This library must be built in a place where CMake `find_package` will be able to find it

## Compiling and Running

### Compiling
To compile the project, first, create a `build` directory and change to that directory:
```
mkdir build && cd build
```
From within the `build` directory, then run `cmake` and `make` as follows:
```
cmake ..
make
```
### Running
The executable will be placed in the `build` directory. From within `build`, you can run the project as follows:
```
./OSM_A_star_search
```
Or to specify a map file:
```
./OSM_A_star_search -f ../<your_osm_file.osm>
```

## Testing

The testing executable is also placed in the `build` directory. From within `build`, you can run the unit tests as follows:
```
./test
```

