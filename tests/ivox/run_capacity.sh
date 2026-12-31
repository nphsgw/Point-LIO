#!/usr/bin/env bash
# Exercise the production capacity without changing the workspace or goldens.
set -euo pipefail
cd "$(dirname "$0")/../.."
image=sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5
git diff --exit-code B-v1 C-v1 -- include/ivox rust/pointlio-ivox
[[ $# == 0 || ( $# == 1 && $1 =~ ^[0-9a-f]{40}$ ) ]] || exit 2
for revision in C-v1 "$@"; do
git archive "$revision" include/ivox rust | docker run --rm -i --network none "$image" bash -ec '
cd /tmp
tar xf -
if [[ $1 == C-v1 ]]; then
cat >capacity.cpp <<EOF
#include <iostream>
#include <pcl/point_types.h>
using namespace std;
#include "include/ivox/ivox3d.h"
int main() {
    using Grid = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT, pcl::PointXYZINormal>;
    Grid::Options opt;
    opt.resolution_ = 2;
    Grid grid(opt);
    Grid::PointVector points(1);
    vector<pair<Grid::KeyType,uint32_t>> evicted;
    for (int i = 0; i <= 1000000; ++i) {
        points[0].x = 2*(i%100);
        points[0].y = 2*(i/100%100);
        points[0].z = 2*(i/10000);
        grid.AddPoints(points, &evicted);
        if (grid.NumValidGrids() != size_t(min(i+1,999999))) return 1;
    }
    if (evicted.size()!=2) return 2;
    for(int i=0;i<2;i++)
        if(evicted[i].first!=Grid::KeyType(i,0,0) || evicted[i].second!=1) return 3;
    cout << "B: 999999 cells, 2 evictions" << endl;
}
EOF
g++ -std=c++14 -O3 capacity.cpp -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -lpcl_common -lglog -o capacity
./capacity
fi
cd rust
mkdir -p pointlio-ivox/examples
cat >pointlio-ivox/examples/capacity.rs <<EOF
use pointlio_ivox::{Ivox, IvoxOptions, Point4};
fn main() {
    let mut grid = Ivox::new(IvoxOptions { resolution: 2., ..Default::default() });
    let mut evicted = vec![];
    for i in 0..=1_000_000 {
        let p = Point4::new((2*(i%100)) as f32, (2*(i/100%100)) as f32, (2*(i/10000)) as f32, 0.);
        grid.add_points(&[p], Some(&mut evicted));
        assert_eq!(grid.num_valid_grids(), (i+1).min(999_999));
    }
    assert_eq!(evicted.len(), 2);
    for (i,e) in evicted.iter().enumerate() {
        assert_eq!((e.key, e.count), ([i as i32,0,0],1));
    }
    println!("$1: 999999 cells, 2 evictions");
}
EOF
CARGO_TARGET_DIR=/tmp/target cargo run --offline --locked --release -p pointlio-ivox --example capacity
' _ "$revision"
done
