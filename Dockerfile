# ベースイメージとしてUbuntu 22.04 LTSを使用
FROM ubuntu:22.04

# コンテナ内で非対話型インストールを有効にする
ENV DEBIAN_FRONTEND=noninteractive

ARG USER_NAME=mitz
ARG PASSWORD=hira95
ARG MUJOCO_VERSION=3.3.5
ARG MUJOCO_TARBALL=mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz
ARG MUJOCO_BASE_URL=https://github.com/google-deepmind/mujoco/releases/download

ENV USER_NAME=${USER_NAME}

# 必要なシステムパッケージをインストール
# - wget: ファイルダウンロード用
# - gnupg, software-properties-common: 外部リポジトリ管理用
# - build-essential: C++コンパイラなどビルドツール
# - libgl1-mesa-dev, libx11-dev: レンダリングに必要なOpenGL関連ライブラリ
# - libglew-dev, libglfw3-dev: Mujocoビューアに必要なレンダリングライブラリ
# - python3-pip: Pythonパッケージマネージャー
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        bash-completion \
        build-essential \
        git \
        glmark2 \
        gnupg \
        libglew-dev \
        libgl1-mesa-dev \
        libglfw3-dev \
        libx11-dev \
        locales \
        lsb-release \
        python3-dev \
        python3-pip \
        software-properties-common \
        sudo \
        terminator \
        tzdata \
        vim \
        wget && \
    rm -rf /var/lib/apt/lists/*
RUN useradd -m -d /home/${USER_NAME} ${USER_NAME} \
        -p $(perl -e 'print crypt("${USER_NAME}", "${PASSWORD}"),"\n"') && \
    echo "${USER_NAME} ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers && \
    mkdir -p /home/${USER_NAME}/.mujoco
RUN locale-gen en_US.UTF-8

# Mujocoの環境変数を設定
ENV MUJOCO_DIR=/home/${USER_NAME}/mujoco
#ENV LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$MUJOCO_DIR/bin
#ENV MUJOCO_KEY_PATH=/home/${USER_NAME}/.mujoco/mjkey.txt

# Mujocoライブラリをダウンロードして配置する
WORKDIR /tmp
RUN wget -q ${MUJOCO_BASE_URL}/${MUJOCO_VERSION}/${MUJOCO_TARBALL} && \
    mkdir -p ${MUJOCO_DIR} && \
    tar -zxf ${MUJOCO_TARBALL} -C ${MUJOCO_DIR} --strip-components=1 && \
    rm ${MUJOCO_TARBALL}

# Pythonバインディングと依存ライブラリをインストール
RUN python3 -m pip install --upgrade pip && \
    pip install --no-cache-dir mujoco

# Mujocoのライセンスキーをコンテナにコピー
# コンテナビルド時にホストマシンから mjkey.txt をコピーする必要があります
# このコマンドは、ビルドコマンドの引数としてキーを指定する場合に機能します
# (例: docker build . --build-arg MUJOCO_KEY_BASE64=$(base64 ~/.mujoco/mjkey.txt))
# または、手動でキーファイルをコンテナにコピーする必要があります
COPY ./mjkey.txt /home/${USER_NAME}/.mujoco/mjkey.txt
# ARG MUJOCO_KEY_BASE64
# RUN if [ -n "$MUJOCO_KEY_BASE64" ]; then \
#     mkdir -p /home/${USER_NAME}/.mujoco && \
#     echo "$MUJOCO_KEY_BASE64" | base64 --decode > /home/${USER_NAME}/.mujoco/mjkey.txt; \
#     fi

RUN mkdir -p /home/${USER_NAME}/.config/terminator
COPY terminator-config /home/${USER_NAME}/.config/terminator/config

RUN chown -R ${USER_NAME}:${USER_NAME} /home/${USER_NAME}
USER ${USER_NAME}
WORKDIR /home/${USER_NAME}
ENV HOME=/home/${USER_NAME}
ENV LANG=en_US.UTF-8 LANGUAGE=en_US:en LC_ALL=en_US.UTF-8

RUN cat <<'EOF' >> ~/.bashrc
export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/home/${USER_NAME}/mujoco/bin
export MUJOCO_PATH=/home/${USER_NAME}/mujoco
export MUJOCO_KEY_PATH=/home/${USER_NAME}/.mujoco/mjkey.txt
EOF

# 作業ディレクトリを設定
WORKDIR /${USER_NAME}/docker/ubuntu22.04/mujoco

# コマンドを実行するためのデフォルトシェルを設定
CMD ["bash"]