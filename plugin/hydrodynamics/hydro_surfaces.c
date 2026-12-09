// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Water bodies of "robosim.hydrodynamics" (fork change 19): the water of an environment is not one flat
// surface under everything, but a list of bodies (a lake at 12 m, a sea at 0 m), each a mean surface
// height and the region of the world plane it lies over.
//
// The region is a set of cells of a grid of square cells: the cells of the environment's terrain whose
// ground a body's level floods (the game's flood fill, WaterBodies.cs). The grid is the one the config
// attribute `surfaces` states; a cell belongs to at most one body (the game refuses an environment whose
// bodies overlap, and so does this file: it is the second check). Two bodies are never next to each other
// by an edge of their cells (the ground between them is dry, or one would flood the other), so a point
// is held by one body, or by none.
//
// Which body a geom is in (hydro_world.c) and which one a rope element or a body's centre of buoyancy is
// in (hydro_flex.c, hydrodynamics.c) is found with hydroSurfaceAt at the point's (x, y): the body whose
// cell holds the point. Where no body does, there is no water: nothing floats and nothing is dragged.
//
// What a point at the edge of a body gets, the one thing this lookup decides, is therefore the body of
// the cell that holds it: a cell is the half-open square of its corner, so a point on a boundary between
// two cells belongs to the cell of the larger coordinates, and the far edge of the grid to its last cell.
// The cells are the game's own (WaterBodies.TryCellAt): a point is in the cell of the terrain that
// the Studio and the game draw under it.
//
// Layout of the numbers of the attribute `surfaces` (MuJoCo world frame, separated by blanks):
//     x0 y0 cell columns rows       the grid: the corner with the smallest x and y [m], the side of a cell
//                                   [m] (> 0), and the number of cells along x and along y (whole, >= 1)
//     then, per body:
//       level nRuns                 the height of its mean surface [m] (any number), and its number of runs
//                                   (whole, >= 1)
//       row column count            per run: the cells of one row of the grid, from `column`, `count` of
//                                   them (whole; 0 <= row < rows, 0 <= column, 1 <= count, column + count
//                                   <= columns)
//   The cell (column, row) is the square from (x0 + column cell, y0 + row cell) to the corner a cell
//   further along both. For a terrain centred on the origin, x0 = -columns cell / 2 and y0 = -rows cell / 2
//   (the game's z is MuJoCo's y).
//
// Memory and threads. hydroSurfacesCreate allocates one block, which hydroSurfaceAt only reads, so the
// lookup allocates nothing and different threads may call it. The block holds 2 bytes for each cell.

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mujoco.h>
#include "hydro_surfaces.h"

// The body number that a dry cell holds; the bodies are numbered from 0 below it. kMaxCells bounds the
// memory a text can ask for (2 bytes for each cell: 8 MiB); it is a limit of this code, not of physics.
enum { kNoBody = 0xFFFF, kMaxCells = 1 << 22 };

struct HydroSurfaces {
  mjtNum x0, y0;        // the corner of the grid with the smallest x and y
  mjtNum cell;          // the side of a cell
  int columns, rows;
  int nbody;
  mjtNum* level;        // the height of the mean surface of each body, in the same block
  uint16_t* body;       // columns x rows, row by row: the body that holds each cell, kNoBody for dry ground
};

// 1 when x is a whole number from `least` to `most` (both within the range of an int); *whole gets it.
static int hydroSurfaceWhole(mjtNum x, mjtNum least, mjtNum most, int* whole) {
  if (!(x >= least && x <= most)) return 0;
  const int value = (int)x;
  if (value != x) return 0;
  *whole = value;
  return 1;
}

// Checks the grid and the shape of the bodies and counts the bodies. Returns NULL on success, or the
// reason why the numbers are malformed; *body is then the body (from 0) that the reason is about, or -1
// for the grid.
static const char* hydroSurfacesCheck(const mjtNum* number, int n, int* columns, int* rows, int* nbody,
                                      int* body) {
  *body = -1;
  *nbody = 0;
  if (n < 5) return "the grid comes first: x0 y0 cell columns rows, five numbers";
  if (!(number[2] > 0)) return "the size of a cell (its third number) must be greater than 0";
  if (!hydroSurfaceWhole(number[3], 1, kMaxCells, columns)) {
    return "the number of columns (its fourth number) must be a whole number of at least 1";
  }
  if (!hydroSurfaceWhole(number[4], 1, kMaxCells, rows)) {
    return "the number of rows (its fifth number) must be a whole number of at least 1";
  }
  if ((long long)*columns * *rows > kMaxCells) return "the grid has more cells than this plugin reads";

  int at = 5;
  while (at < n) {
    *body = *nbody;
    if (*nbody >= kNoBody) return "there are more bodies than this plugin reads";
    if (at + 2 > n) return "the numbers end inside the header of the body (level nRuns)";
    int runs;
    if (!hydroSurfaceWhole(number[at + 1], 1, (n - at - 2) / 3, &runs)) {
      return "the run count (its second number) must be a whole number of at least 1, and its runs must "
             "fit the numbers (three each)";
    }
    at += 2 + 3 * runs;
    (*nbody)++;
  }
  *body = -1;
  return NULL;
}

int hydroSurfacesCreate(const mjtNum* number, int n, const char* instance_name, HydroSurfaces** out) {
  *out = NULL;

  int columns, rows, nbody, at_body;
  const char* reason = hydroSurfacesCheck(number, n, &columns, &rows, &nbody, &at_body);
  if (reason) {
    if (at_body >= 0) {
      mju_warning("robosim.hydrodynamics instance '%s': attribute 'surfaces', body %d: %s", instance_name,
                  at_body, reason);
    } else {
      mju_warning("robosim.hydrodynamics instance '%s': attribute 'surfaces': %s", instance_name, reason);
    }
    return -1;
  }

  const size_t cells = (size_t)columns * (size_t)rows;
  const size_t bytes = sizeof(HydroSurfaces) + sizeof(mjtNum) * (size_t)nbody + sizeof(uint16_t) * cells;
  HydroSurfaces* surfaces = (HydroSurfaces*)mju_malloc(bytes);
  if (!surfaces) {
    mju_warning("robosim.hydrodynamics instance '%s': could not allocate memory", instance_name);
    return -1;
  }
  surfaces->x0 = number[0];
  surfaces->y0 = number[1];
  surfaces->cell = number[2];
  surfaces->columns = columns;
  surfaces->rows = rows;
  surfaces->nbody = nbody;
  surfaces->level = (mjtNum*)(surfaces + 1);
  surfaces->body = (uint16_t*)(surfaces->level + nbody);
  for (size_t i = 0; i < cells; i++) surfaces->body[i] = kNoBody;

  // the runs of each body
  int at = 5;
  for (int b = 0; b < nbody; b++) {
    surfaces->level[b] = number[at];
    const int runs = (int)number[at + 1];
    at += 2;
    for (int r = 0; r < runs; r++, at += 3) {
      int row, column, count;
      const char* fault = NULL;
      if (!hydroSurfaceWhole(number[at], 0, rows - 1, &row)) {
        fault = "the row of a run must be a whole number from 0 to the last row of the grid";
      } else if (!hydroSurfaceWhole(number[at + 1], 0, columns - 1, &column)) {
        fault = "the column of a run must be a whole number from 0 to the last column of the grid";
      } else if (!hydroSurfaceWhole(number[at + 2], 1, columns - column, &count)) {
        fault = "the count of a run must be a whole number of at least 1 that stays inside the row";
      }
      if (fault) {
        mju_warning("robosim.hydrodynamics instance '%s': attribute 'surfaces', body %d, run %d (%g %g %g): %s",
                    instance_name, b, r, number[at], number[at + 1], number[at + 2], fault);
        mju_free(surfaces);
        return -1;
      }
      uint16_t* first = surfaces->body + (size_t)row * (size_t)columns + (size_t)column;
      for (int i = 0; i < count; i++) {
        if (first[i] != kNoBody) {
          mju_warning("robosim.hydrodynamics instance '%s': attribute 'surfaces': body %d and body %d both hold "
                      "the cell in column %d of row %d; a cell belongs to one body",
                      instance_name, (int)first[i], b, column + i, row);
          mju_free(surfaces);
          return -1;
        }
        first[i] = (uint16_t)b;
      }
    }
  }
  *out = surfaces;
  return 0;
}

void hydroSurfacesDestroy(HydroSurfaces* surfaces) {
  mju_free(surfaces);
}

int hydroSurfaceAt(const HydroSurfaces* surfaces, mjtNum x, mjtNum y, mjtNum* level) {
  const mjtNum u = (x - surfaces->x0) / surfaces->cell;
  const mjtNum v = (y - surfaces->y0) / surfaces->cell;
  if (!(u >= 0 && u <= surfaces->columns && v >= 0 && v <= surfaces->rows)) return 0;  // off the grid, or NaN

  int column = (int)u, row = (int)v;  // u and v are not negative: the cast is the floor
  if (column >= surfaces->columns) column = surfaces->columns - 1;  // the far edge of the grid
  if (row >= surfaces->rows) row = surfaces->rows - 1;
  const uint16_t body = surfaces->body[(size_t)row * (size_t)surfaces->columns + (size_t)column];
  if (body == kNoBody) return 0;
  *level = surfaces->level[body];
  return 1;
}
