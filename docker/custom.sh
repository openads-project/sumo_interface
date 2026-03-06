add-apt-repository ppa:sumo/stable 
apt-get update 
apt-get install -y sumo
apt-get install -y libsdl2-dev libsdl2-ttf-dev

mkdir -p /sumo-config/net
mkdir -p /sumo-config/rou
mkdir -p /sumo-config/data

# Copy example files into /sumo-config
cp /docker-ros/additional-files/example/example.net.xml /sumo-config/net/example.net.xml
cp /docker-ros/additional-files/example/example.rou.xml /sumo-config/rou/example.rou.xml
cp /docker-ros/additional-files/example/example.sumocfg /sumo-config/example.sumocfg

# Copy additional files into /sumo-config
cp /docker-ros/additional-files/carlavtypes.rou.xml /sumo-config/carlavtypes.rou.xml
cp /docker-ros/additional-files/viewsettings.xml /sumo-config/viewsettings.xml
cp /docker-ros/additional-files/data/vtypes.json /sumo-config/data/vtypes.json

# Fetch net files from locations repository
wget -O /sumo-config/net/package.tar.gz https://gitlab.ika.rwth-aachen.de/api/v4/projects/2173/packages/generic/sumo-maps/addition-sumo-maps/sumo-maps.tar.gz?access_token=$GIT_HTTPS_PASSWORD

tar -xzf /sumo-config/net/package.tar.gz -C /sumo-config/net/
rm -rf /sumo-config/net/package.tar.gz

# Generate route files and a sumocfg file for each .net, .rou pair
for net_file in /sumo-config/net/*.net.xml; do
    base=$(basename "$net_file" .net.xml)
    python /usr/share/sumo/tools/randomTrips.py -n "$net_file" -r "/sumo-config/rou/${base}.rou.xml"

    cat > "/sumo-config/${base}.sumocfg" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<configuration xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/sumoConfiguration.xsd">

    <input>
        <net-file value="net/${base}.net.xml"/>
        <route-files value="rou/${base}.rou.xml"/>
    </input>

</configuration>
EOF
done