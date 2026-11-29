/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2022-2025, Verdant Consultants, LLC.
 */

#pragma once

#include <boost/asio.hpp>
#include <boost/thread.hpp>
#include <atomic>
#include <memory>
#include <thread>

#include "gs_results.h"
#include "gs_sim_interface.h"

using namespace boost::asio;
using ip::tcp;

// Base class for representing and transferring Golf Sim results over sockets

namespace golf_sim {

    class GsSimSocketInterface : public GsSimInterface {

    public:
        GsSimSocketInterface();
        virtual ~GsSimSocketInterface();

        // Returns true iff the SimSocket interface is to be used
        static bool InterfaceIsPresent();

        // Must be called before SendResults is called.
        virtual bool Initialize();

        // Deals with, for example, shutting down any socket connection
        virtual void DeInitialize();

        // Connected and the receive thread is still alive.
        virtual bool IsConnected();

        virtual bool SendResults(const GsResults& results);

        virtual void ReceiveSocketData();

    public:

        std::string socket_connect_address_;
        std::string socket_connect_port_;

    protected:

        virtual std::string GenerateResultsDataToSend(const GsResults& results);
        
        virtual bool ProcessReceivedData(const std::string received_data);

        // Called on the receive thread when the simulator closes the connection (0-length read or
        // EOF), before the thread ends. Default: nothing. GsGSProInterface marks the shot mode
        // disconnected (shot_mode.h).
        virtual void OnSimDisconnected() {}

        // Default behavior here is just to send the message to the socket and 
        // return the number of bytes written
        virtual int SendSimMessage(const std::string& message);

    protected:

        tcp::socket* socket_ = nullptr;
        boost::asio::io_context* io_context_ = nullptr;

        std::unique_ptr<std::thread> receiver_thread_ = nullptr;

        // TBD - Is this thread safe?
        std::atomic<bool> receive_thread_exited_{ false };

        // Set while DeInitialize shuts the receiver down, so that its end is not logged as a lost connection.
        std::atomic<bool> teardown_requested_{ false };

        boost::mutex sim_socket_receive_mutex_;
        boost::mutex sim_socket_send_mutex_;
    };

}
