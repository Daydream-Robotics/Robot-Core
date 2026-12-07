# NIS of every main_ekf_ measurement over time, with the consistent mean and the gate (#192).
#
#   gnuplot -e "dir='path/to/run'" common-utils/gnuplot/ekf/nis.gp
#
# Points near the dotted line at 3 (EKF_POSE_DOF) are what a consistent filter gives. A cloud well
# above it is an overconfident filter (P or R too small), well below is underconfident.

if (!exists("dir")) dir = "."
set datafile separator ","
set key autotitle columnhead
set terminal pngcairo size 1200,500
set output dir."/nis.png"
set title "main\\_ekf\\_ NIS per measurement"
set xlabel "time (s)"
set ylabel "d²"
set logscale y

# the starting gate, FULL_EKF_GATE (χ² 3-DOF 99%). a gate changed with setSourceConfig() during the run isn't shown
gate = 11.34
dof = 3

plot dir."/update.csv" using ($2/1e6):(column("tooOld") == 0 && column("accepted") == 1 ? column("nis") : 1/0) with points pt 7 ps 0.5 title "accepted", \
     dir."/update.csv" using ($2/1e6):(column("tooOld") == 0 && column("accepted") == 0 ? column("nis") : 1/0) with points pt 6 ps 0.7 title "rejected", \
     dof with lines dt 3 title "DOF (consistent mean)", \
     gate with lines dt 2 title "gate"
