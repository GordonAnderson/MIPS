// QSCAN pause test script: counts its runs and records the longest time between two runs.
// While QSCAN blocks the main loop the script must not run, so after a scan maxgap is about
// the scan time. Variables: 0 = runs, 1 = last, 2 = maxgap (read with GSCRIPTVAR).
var runs;
var last;
var maxgap;
m = millis();
if (runs > 0) {
  g = m - last;
  if (g > maxgap) {
    maxgap = g;
  }
}
last = m;
runs = runs + 1;
