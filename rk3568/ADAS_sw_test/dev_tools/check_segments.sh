#!/bin/bash
cd .
echo "== 273~296 每1s指标 =="
awk -F, 'NR>1 && $1>=272.5 && $1<=296.5 && (NR%30==0) {printf "t=%6.1f sc=%d mu=%6.1f dmu=%6.1f rhi=%.3f r50=%.3f\n",$1,$2,$3,$4,$5,$6}' .tmp/val_enh/log.csv
echo "== 308~336 每1s指标 =="
awk -F, 'NR>1 && $1>=308.0 && $1<=336.5 && (NR%30==0) {printf "t=%6.1f sc=%d mu=%6.1f dmu=%6.1f rhi=%.3f r50=%.3f\n",$1,$2,$3,$4,$5,$6}' .tmp/val_enh/log.csv
echo "== 该区间的截图样本 =="
ls .tmp/val_enh/ | grep -e "_sc2_" -e "_sc5_" -e "_sc6_" -e "_sc3_" | sort
