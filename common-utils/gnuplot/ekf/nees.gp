# NEES of main_ekf_ against ground truth over time, simulated runs only (#192).
#
#   gnuplot -e "dir='path/to/replay_out'" common-utils/gnuplot/ekf/nees.gp
#
# Needs nees.csv (tUs,nees), which ekf_replay writes next to report.txt for runs with a truth.csv.

if (!exists("dir")) dir = "."
set datafile separator ","
set key autotitle columnhead
set terminal pngcairo size 1200,500
set output dir."/nees.png"
set title "main\\_ekf\\_ NEES against truth"
set xlabel "time (s)"
set ylabel "eᵀ P⁻¹ e"
set logscale y

dof = 3

# TODO(#192): ekf_replay writes nees.csv with one row per main row that had a true pose
plot dir."/nees.csv" using ($1/1e6):2 with lines title "NEES", \
     dof with lines dt 3 title "DOF (consistent mean)"
