from indoor3d import World, scene, grid_search, rrt_star, length

world = World(scene("indoor"), 0.30)
paths = {
    "A*": grid_search(world, 0.25),
    "Theta*": grid_search(world, 0.25, theta=True),
    "RRT*": rrt_star(world, iterations=3000, seed=7),
}
for name, path in paths.items():
    if path:
        assert world.valid(path)
        print(name, round(length(path), 2), "m")
    else:
        print(name, "No path found")
