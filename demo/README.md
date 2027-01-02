# Demo page

Draw walls in a room and watch three planners look for a way through it: A* on the grid, a random
tree, and a pull towards the goal with a push from the walls.

It is also an example to copy: `src/lib.rs` asks all three planners for a path through the same room.

```sh
rustup target add wasm32-unknown-unknown
./demo/build.sh
python3 -m http.server -d demo/site   # then open http://localhost:8000
```

`cargo test` in this folder checks that the examples show what the page says they show.

The page is published by hand: run the "Demo page" workflow with `publish` ticked. Nothing publishes
it automatically.
