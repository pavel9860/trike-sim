set -e
node tests/run.js | tail -1
node tests/layers.js | tail -1
node tests/sim.js | tail -1
