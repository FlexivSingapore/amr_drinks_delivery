# Stage 1: Build React app
FROM node:18 AS build

WORKDIR /app

# Copy package files and install dependencies
COPY package.json package-lock.json* ./
RUN npm install

# Copy source files and build the React app
COPY . ./
RUN npm run build

# Stage 2: Serve with Nginx
FROM nginx:stable-alpine

# Remove default nginx website
RUN rm -rf /usr/share/nginx/html/*

# Copy build output to nginx folder
COPY --from=build /app/build /usr/share/nginx/html

# Copy your custom nginx config file into container
COPY ./nginx.conf /etc/nginx/conf.d/default.conf

EXPOSE 80

CMD ["nginx", "-g", "daemon off;"]

# docker build -t [WHATEVER NAME YOU WANT] .
# docker run -d --name [NAME OF THE CONTAINER] -p 80:80 --network [use same name for both] [NAME OF THE IMAGE]
# docker ps -a 
# docker stop [container name]
# docker rm [container name]

# docker network create (FOR SHARED NETWORK)

#docker network create agv-net
#docker run -d --name fastapi --network agv-net agv-backend
#docker run -d --name frontend --network agv-net agv-frontend

# login to ECR
# aws ecr get-login-password --region ap-southeast-1 | docker login --username AWS --password-stdin 025050981090.dkr.ecr.ap-southeast-1.amazonaws.com

# tagging example (after building)
# docker tag fastapi-backend:latest 025050981090.dkr.ecr.ap-southeast-1.amazonaws.com/fastapi-backend:latest
# docker push 025050981090.dkr.ecr.ap-southeast-1.amazonaws.com/fastapi-backend:latest

