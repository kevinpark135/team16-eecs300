#ifndef TEAM16_EECS300_INTEGRATED_SRC_REGIONS_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_REGIONS_HPP

/*
 * Both sensors mark cells in a flat array called mask. LiDAR marks objects
 * above the floor. The camera marks pixels warmer than the empty doorway.
 * Starting from one true cell, find the whole patch that touches it.
 *
 * REQUIRES: mask and cells each have room for width * height entries.
 *           start is a marked cell in the grid.
 * MODIFIES: Clears this region in mask and writes its indices to cells.
 * EFFECTS: Returns the number of cells connected by edges or corners.
 */
inline int collect_region(bool mask[], int width, int height, int start, int cells[]) {
  int count = 1;
  cells[0] = start;
  mask[start] = false;

  /*
   * Each new neighbor goes at the end of cells, so this loop visits it later.
   * Clearing its mark right away prevents two neighbors from adding it twice.
   */
  for (int i = 0; i < count; ++i) {
    const int row = cells[i] / width;
    const int col = cells[i] % width;
    for (int y = row - 1; y <= row + 1; ++y) {
      if (y < 0 || y >= height) { continue; }
      for (int x = col - 1; x <= col + 1; ++x) {
        if (x < 0 || x >= width) { continue; }
        const int next = y * width + x;
        if (mask[next]) {
          mask[next] = false;
          cells[count++] = next;
        }
      }
    }
  }
  return count;
}

#endif // TEAM16_EECS300_INTEGRATED_SRC_REGIONS_HPP
