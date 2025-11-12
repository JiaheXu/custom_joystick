sudo apt-get update
sudo apt-get install -y i2c-tools python3-pip

pip3 install adafruit-circuitpython-ads1x15 -i https://pypi.tuna.tsinghua.edu.cn/simple

i2cdetect -y 7

sudo apt-get update
sudo apt-get install -y python3-smbus python3-pip
pip3 install smbus2 -i https://pypi.tuna.tsinghua.edu.cn/simple

sudo apt-get install -y python3-pip python3-dev libgpiod2
pip3 install adafruit-blinka -i https://pypi.tuna.tsinghua.edu.cn/simple


pip3 install Jetson.GPIO -i https://pypi.tuna.tsinghua.edu.cn/simple
