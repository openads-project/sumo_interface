add-apt-repository ppa:sumo/stable 
apt-get update 
apt-get install -y sumo
apt-get install -y libsdl2-dev libsdl2-ttf-dev

mkdir -p /data/maps

wget -O /data/maps/package.tar.gz https://gitlab.ika.rwth-aachen.de/api/v4/projects/2173/packages/generic/sumo-maps/addition-sumo-maps/sumo-maps.tar.gz?access_token=$GIT_HTTPS_PASSWORD

tar -xzf /data/maps/package.tar.gz -C /data/maps
rm -rf /data/maps/package.tar.gz