add-apt-repository ppa:sumo/stable 
apt-get update 
apt-get install -y sumo-dev
apt-get install -y libsdl2-dev libsdl2-ttf-dev

set -e

SUMO_CONFIG_DIR=/sumo-config

echo "[setup] Creating SUMO config directories..."
mkdir -p "${SUMO_CONFIG_DIR}/net"
mkdir -p "${SUMO_CONFIG_DIR}/rou"
mkdir -p "${SUMO_CONFIG_DIR}/data"

# Copy static additional files into /sumo-config
cp /docker-ros/additional-files/carlavtypes.rou.xml "${SUMO_CONFIG_DIR}/carlavtypes.rou.xml"
cp /docker-ros/additional-files/viewsettings.xml "${SUMO_CONFIG_DIR}/viewsettings.xml"
cp /docker-ros/additional-files/data/vtypes.json "${SUMO_CONFIG_DIR}/data/vtypes.json"

# Fetch net files from locations repository
if [ -z "$GIT_HTTPS_PASSWORD" ]; then
    echo "[setup] ERROR: GIT_HTTPS_PASSWORD build arg is not set. Cannot download SUMO maps." >&2
    exit 1
fi

echo "[setup] Downloading SUMO maps..."
wget -q -O "${SUMO_CONFIG_DIR}/net/package.tar.gz" \
    "https://gitlab.ika.rwth-aachen.de/api/v4/projects/2173/packages/generic/sumo-maps/main/sumo-maps.tar.gz?access_token=${GIT_HTTPS_PASSWORD}"

tar -xzf "${SUMO_CONFIG_DIR}/net/package.tar.gz" -C "${SUMO_CONFIG_DIR}/net/"
rm -f "${SUMO_CONFIG_DIR}/net/package.tar.gz"

# Generate route files and a sumocfg file for each .net.xml file
for net_file in "${SUMO_CONFIG_DIR}/net/"*.net.xml; do
    base=$(basename "$net_file" .net.xml)
    echo "[setup] Generating routes for ${base}..."

    python3 /usr/share/sumo/tools/randomTrips.py \
        -n "$net_file" \
        -r "${SUMO_CONFIG_DIR}/rou/${base}.rou.xml" \
        --max-num-vehicles 100 \
        --insertion-density 30 \
        --time-to-teleport 300 \
        --binomial 10 \
        --fringe-factor 10 \
        -L

    cat > "${SUMO_CONFIG_DIR}/${base}.sumocfg" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<configuration xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/sumoConfiguration.xsd">

    <input>
        <net-file value="net/${base}.net.xml"/>
        <route-files value="rou/${base}.rou.xml,carlavtypes.rou.xml"/>
    </input>

</configuration>
EOF
    echo "[setup] Created ${base}.sumocfg"
done

echo "[setup] SUMO config setup complete."