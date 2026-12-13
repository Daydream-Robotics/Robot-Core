# Field track of main_ekf_, the measurements and, for simulated runs, the truth (#192).
#
#   gnuplot -e "dir='path/to/run'" common-utils/gnuplot/ekf/track.gp
#
# Frame from docs/FIELD_FRAME.md: +X away from the red driver station, +Y left, inches.

if (!exists("dir")) dir = "."
set datafile separator ","
set key autotitle columnhead
set terminal pngcairo size 900,900
set output dir."/track.png"
set title "main\\_ekf\\_ track"
set xlabel "x (in)"
set ylabel "y (in)"
set size ratio -1
set xrange [-72:72]
set yrange [-72:72]
set grid

# truth.csv only exists for simulated runs, so it's plotted only if the file is there
has_truth = (GPVAL_SYSNAME eq "Windows_NT" || GPVAL_SYSNAME[1:7] eq "Windows") \
    ? (system("if exist \"".dir."\\truth.csv\" (echo 1) else (echo 0)") + 0) \
    : (system("test -f \"".dir."/truth.csv\" && echo 1 || echo 0") + 0)

plot dir."/main.csv" using "x":"y" with lines lw 2 title "main\\_ekf\\_", \
     dir."/update.csv" using (column("accepted") == 1 ? column("x") : 1/0):"y" with points pt 7 ps 0.4 title "accepted measurements", \
     dir."/update.csv" using (column("accepted") == 0 ? column("x") : 1/0):"y" with points pt 6 ps 0.6 title "rejected measurements", \
     (has_truth ? dir."/truth.csv" : 1/0) using "x":"y" with lines dt 2 title "truth"
