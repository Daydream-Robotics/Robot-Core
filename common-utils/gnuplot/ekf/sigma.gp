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

# largest σ in each panel, so each reset's line reaches the top of its panel
stats dir."/main.csv" using (sqrt(column("P00")) > sqrt(column("P11")) ? sqrt(column("P00")) : sqrt(column("P11"))) nooutput name "XY"
stats dir."/main.csv" using (sqrt(column("P22")) * 180 / pi) nooutput name "TH"

set xlabel "time (s)"
set ylabel "σ (in)"
plot dir."/main.csv" using ($1/1e6):(sqrt(column("P00"))) with lines title "σx", \
     dir."/main.csv" using ($1/1e6):(sqrt(column("P11"))) with lines title "σy", \
     dir."/reset.csv" using ($1/1e6):(0):(0):(XY_max) with vectors nohead dt 2 lc "gray" title "reset"

set ylabel "σθ (deg)"
plot dir."/main.csv" using ($1/1e6):(sqrt(column("P22")) * 180 / pi) with lines title "σθ", \
     dir."/reset.csv" using ($1/1e6):(0):(0):(TH_max) with vectors nohead dt 2 lc "gray" title "reset"

unset multiplot
