# main_ekf_ standard deviations over time, with resets marked (#192).
#
#   gnuplot -e "dir='path/to/run'" common-utils/gnuplot/ekf/sigma.gp
#
# Should shrink at each accepted measurement and grow between them. Growing without bound means
# measurements are being rejected or aren't arriving.

if (!exists("dir")) dir = "."
set datafile separator ","
set key autotitle columnhead
set terminal pngcairo size 1200,700
set output dir."/sigma.png"
set multiplot layout 2,1 title "main\\_ekf\\_ uncertainty"

set xlabel "time (s)"
set ylabel "σ (in)"
plot dir."/main.csv" using ($1/1e6):(sqrt(column("P00"))) with lines title "σx", \
     dir."/main.csv" using ($1/1e6):(sqrt(column("P11"))) with lines title "σy"

set ylabel "σθ (deg)"
plot dir."/main.csv" using ($1/1e6):(sqrt(column("P22")) * 180 / pi) with lines title "σθ"

# TODO(#192): vertical lines at each reset.csv time
unset multiplot
