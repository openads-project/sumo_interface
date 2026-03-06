add-apt-repository ppa:sumo/stable 
apt-get update 
apt-get install -y sumo
apt-get install -y libsdl2-dev libsdl2-ttf-dev

mkdir -p /data/maps

# Fetch net files from locations repository
wget -O /data/maps/package.tar.gz https://gitlab.ika.rwth-aachen.de/api/v4/projects/2173/packages/generic/sumo-maps/addition-sumo-maps/sumo-maps.tar.gz?access_token=$GIT_HTTPS_PASSWORD

tar -xzf /data/maps/package.tar.gz -C /data/net/
rm -rf /data/maps/package.tar.gz

# Generate route files and a sumocfg file for each net, rou pair
mkdir -p /data/rou

for net_file in /data/net/*.net.xml; do
    base=$(basename "$net_file" .net.xml)
    python /usr/share/sumo/tools/randomTrips.py -n "$net_file" -r "/data/rou/${base}.rou.xml"

    cat > "/data/${base}.sumocfg" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<configuration xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/sumoConfiguration.xsd">

    <input>
        <net-file value="net/${base}.net.xml"/>
        <route-files value="rou/${base}.rou.xml"/>
    </input>

</configuration>
EOF
done