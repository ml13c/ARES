import csv
import matplotlib.pyplot as plt

# Lists for field boundary
boundary_lat = []
boundary_lon = []

# Lists for robot route
route_lat = []
route_lon = []

# Rock detections
rock_lat = []
rock_lon = []
rock_id = []

# Weed detections
weed_lat = []
weed_lon = []
weed_id = []

# Unknown detections
unknown_lat = []
unknown_lon = []
unknown_id = []


with open("../build/Debug/mission_map.csv", "r") as file:

    reader = csv.DictReader(file)

    for row in reader:

        if row["type"] == "boundary":
            boundary_lat.append(float(row["latitude"]))
            boundary_lon.append(float(row["longitude"]))

        elif row["type"] == "route":
            route_lat.append(float(row["latitude"]))
            route_lon.append(float(row["longitude"]))

        elif row["type"] == "Rock":
            rock_lat.append(float(row["latitude"]))
            rock_lon.append(float(row["longitude"]))
            rock_id.append(row["id"])

        elif row["type"] == "Weed":
            weed_lat.append(float(row["latitude"]))
            weed_lon.append(float(row["longitude"]))
            weed_id.append(row["id"])

        elif row["type"] == "Unknown":
            unknown_lat.append(float(row["latitude"]))
            unknown_lon.append(float(row["longitude"]))
            unknown_id.append(row["id"])


# Close the field boundary
if len(boundary_lat) > 0:
    boundary_lat.append(boundary_lat[0])
    boundary_lon.append(boundary_lon[0])


plt.figure(figsize=(8, 8))

# Draw field boundary
plt.plot(
    boundary_lon,
    boundary_lat,
    marker="o",
    linewidth=2,
    label="Field Boundary"
)

# Draw robot route
plt.plot(
    route_lon,
    route_lat,
    marker=".",
    linewidth=1,
    label="Robot Route"
)

# Robot starting location
if len(route_lat) > 0:
    plt.scatter(
        route_lon[0],
        route_lat[0],
        marker="*",
        s=200,
        label="Robot Start"
    )

# Draw rock detections
plt.scatter(
    rock_lon,
    rock_lat,
    marker="o",
    s=80,
    label="Rock"
)

# Draw weed detections
plt.scatter(
    weed_lon,
    weed_lat,
    marker="^",
    s=80,
    label="Weed"
)

# Draw unknown detections
plt.scatter(
    unknown_lon,
    unknown_lat,
    marker="s",
    s=80,
    label="Unknown"
)

# Label rock IDs
for i in range(len(rock_lat)):
    plt.text(
        rock_lon[i],
        rock_lat[i],
        rock_id[i],
        fontsize=8
    )

# Label weed IDs
for i in range(len(weed_lat)):
    plt.text(
        weed_lon[i],
        weed_lat[i],
        weed_id[i],
        fontsize=8
    )

# Label unknown IDs
for i in range(len(unknown_lat)):
    plt.text(
        unknown_lon[i],
        unknown_lat[i],
        unknown_id[i],
        fontsize=8
    )

plt.xlabel("Longitude")
plt.ylabel("Latitude")

plt.title("ARES Mission Planner - Obstacle Map")

plt.legend()

plt.grid(True)

plt.show()