#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include "RcUpdater.hpp"
#include "utils/logger.hpp"
#include "utils/Utils.hpp"

#include "Modules_Lib/ModulesDefs.hpp"
#include <systemd/sd-journal.h>
#include <cstdlib>

static std::mutex m_StatusMutex;
static const char* tempFilePath = "/data/firmware/";
static const char* lockFilePath = "/tmp/update.lock";
static CFile updateFile;
static CFile lockFile;

namespace Modules
{
Updater::Updater(ModuleDefs::DeviceType moduleID_, std::string name) :
Base(moduleID_, name), Adapter::UpdateAdapter(name), m_Buffer(10), m_UpdateStatusBuffer(25)
{
    Logger* logger = Logger::getLoggerInst();
    logger->log(Logger::LOG_LVL_INFO, "Updater object initialized\r\n");

    setInputAdapter(static_cast<Adapter::AdapterBase*>(static_cast<Adapter::UpdateAdapter*>(this)));
    Base::SetTimerPeriod(1000);  // Set timer period to 1 second
}


Updater::~Updater()
{
    if (updateFile.isOpen())
    {
        updateFile.close();
    }

    if (lockFile.isOpen())
    {
        lockFile.close();
    }
}

/**
 * @brief Initialize the updater module
 * 
 * @return int Error code
 */
int Updater::init(void)
{
    int ret = 0;

    ret = Base::moduleRegisterCommand(RequestFirmwareRev, &Updater::reqRevHandler                  );
    ret = Base::moduleRegisterCommand(PrepareForUpdate,   &Updater::initUpdateHandler              );
    ret = Base::moduleRegisterCommand(UploadFirmwareData, &Updater::uploadFirmwareDataHandler      );
    ret = Base::moduleRegisterCommand(InstallFirmware,    &Updater::installFirmwareHandler         );
    ret = Base::moduleRegisterCommand(UpdaterCleanState,  &Updater::OnUpdateServerCleanStateHandler);
    ret = Base::moduleRegisterCommand(QueryUpdateStatus,  &Updater::queryUpdateStatusHandler       );
    ret = Base::moduleRegisterCommand(UpdaterFinalize,    &Updater::finalizeUpdateHandler          );

    // Define the module payload
    Base::DefinePayloadLoc(sizeof(UpdaterReqHeader));

    // Initialize the network adapter for the internal updater server if needed
    m_updaterServerAdapter = this->CommsAdapter->OpenNetworkAdapter<NetworkProxy>
    (getName(), WebAppIface::UPDATER_APP_PORT, 0, true);
    if (!m_updaterServerAdapter)
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to create network adapter for internal updater server\r\n");
        return -1;
    }

    m_updaterServerAdapter->setParent(this->getName());
    m_updaterServerAdapter->registerCallbacks
    (
        this,
        &Updater::OnWebAppDoorBell,
        &Updater::OnUpdateServerDoorBell
    );

    // Remove any existing .swu and .lock files in the temporary firmware directory
    assert(CFile::RemoveAll(const_cast<char*>(tempFilePath), const_cast<char*>("*.swu")) == 0);
    assert(CFile::RemoveAll(const_cast<char*>(tempFilePath), const_cast<char*>("*.lock")) == 0);

    return ret;
}

void Updater::reqRevHandler(val_type_t val, const std::vector<char>& payload)
{
    (void)val;
    (void)payload;

    // Respond with the current firmware revision of the updater module
    mLogger->log(Logger::LOG_LVL_INFO, "Request for firmware revision received\r\n");
    std::string rev = Utils::GetOEVersion();
    std::vector<char> response(rev.begin(), rev.end());
    Base::DoAck(true, response);
}

void Updater::initUpdateHandler(val_type_t val, const std::vector<char>& payload)
{
    (void)val;
    Logger* logger = Logger::getLoggerInst();

    // Perform necessary steps to prepare the system for an update, such as stopping motors and closing connections
    if (payload.size() == 0)
    {
        logger->log(Logger::LOG_LVL_ERROR, "PrepareForUpdate command received with empty payload\r\n");
        Base::DoAck(false, {});
        return;
    }

    // Acquire the update lock before touching anything else. This fails
    // atomically if the lock is already held -- whether by another process,
    // or by this one from a prior update that was never finalized.
    if (lockFile.open(lockFilePath, "wb") < 0)
    {
        logger->log(Logger::LOG_LVL_ERROR, "Failed to acquire update lock. Another update may be in progress\r\n");
        Base::DoAck(false, {});
        return;
    }

    // If open, close before starting a new update
    if (updateFile.isOpen())
    {
        // Do file cleanup
        logger->log(Logger::LOG_LVL_INFO, "Closing previously opened update file\r\n");
        updateFile.close();
    }

    std::string fileName(payload.begin(), payload.end());
    m_UpdateFileInfo.fileName = fileName;

    // Strip filepath
    std::filesystem::path path(fileName);
    fileName = std::string(tempFilePath) + path.filename().string();
    updateFile.open(fileName, "wb");
    if (!updateFile.isOpen())
    {
        logger->log(Logger::LOG_LVL_ERROR, "Failed to open update file\r\n");
        lockFile.close();
        Base::DoAck(false, {});
        return;
    }

    // Command motor shut off
    if (motorAdapter && motorAdapter->stopCmd() < 0)
    {
        updateFile.close();
        lockFile.close();
        Base::DoAck(false, {});
        return;
    }

    if (m_fwFileAdapter.get() != nullptr)
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Closing existing network adapter for firmware file transfers\r\n");
        m_fwFileAdapter->closeSocket();
        m_fwFileAdapter.reset();
    }

    // Open network adapter for firmware file transfers
    if (!m_fwFileAdapter)
    {
        m_fwFileAdapter = this->CommsAdapter->OpenNetworkAdapter<NetworkTcpServer, Adapter::CommsAdapter::MaxUDPPacketSize>
            (getName(), 0, 0);
        if (!m_fwFileAdapter)
        {
            mLogger->log(Logger::LOG_LVL_ERROR, "Failed to create network adapter for firmware file transfers\r\n");
            updateFile.close();
            lockFile.close();
            Base::DoAck(false, {});
            return;
        }
        m_fwFileAdapter->onConnected = [this]()
        {
            // Simulate the enter key press to show the invitation prompt
            mLogger->log(Logger::LOG_LVL_INFO, "Firmware file transfer network adapter connected\r\n");
        };
        m_fwFileAdapter->setParent(this->getName());
        this->CommsAdapter->startReceive(
            *m_fwFileAdapter,
            std::bind(&Updater::OnFileWrite, this, std::placeholders::_1),
            false);
    }

    m_UpdateStopped.store(false);  // Reset the update stopped flag
    m_UpdateInProgCtr = 0;  // Reset the update in progress counter
    m_UpdateInProgress.store(true);
    mLogger->log(Logger::LOG_LVL_INFO, "Initializing update file with name: %s\r\n", fileName.c_str());
    Base::DoAck(true, m_fwFileAdapter->getPreferredSrcPort());
}

void Updater::uploadFirmwareDataHandler(val_type_t val, const std::vector<char>& payload)
{
    using json = nlohmann::json;
    (void) val;
    json j = json::parse(payload.begin(), payload.end());
    if (j.contains("path"))
    {
        std::string path = j["path"].get<std::string>();
        CFile file(path.c_str(), "rw");
        if (!file.isOpen())
        {
            mLogger->log(Logger::LOG_LVL_ERROR, "Failed to open firmware file for writing: %s\r\n", path.c_str());
            Base::DoAck(false, {});
            return;
        }
        std::vector<char> data(j["data"].get<std::string>().begin(), j["data"].get<std::string>().end());
        size_t bytesWritten = file.write(data);
        if (bytesWritten != data.size())
        {
            mLogger->log(Logger::LOG_LVL_ERROR, "Failed to write all firmware data to file: %s. Written: %zu, Expected: %zu\r\n", path.c_str(), bytesWritten, data.size());
            Base::DoAck(false, {});
            return;
        }
    }
    else
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Missing 'path' field in firmware upload command\r\n");
        Base::DoAck(false, {});
        return;
    }

    Base::DoAck(true, {});
}

void Updater::installFirmwareHandler(val_type_t val, const std::vector<char>& payload)
{
    (void) val;
    m_UpdateInProgCtr = 0;  // Reset the update in progress counter

    using json = nlohmann::json;
    json j =
    {
        {"command",   WebAppIface::INITIATE_UPDATE },
        {"file_path", updateFile.getFilePath() }
    };

    if (val.u8)  // If the server sets val, this is meant for the motor controller
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Forwarding firmware installation command to motor controller\r\n");
        Base::DoSendMsg(payload, ModuleDefs::DeviceType::MotorControllerModule, {});
        Base::DoAck(true, {});
        return;
    }
    else
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Firmware installation status: %s\r\n", j.dump().c_str());
        m_updaterServerAdapter->dispatchUpdater(j);
        {
            std::lock_guard<std::mutex> lock(m_CondMutex);
            m_StatusCv.notify_all();
        }
        Base::DoAck(true, {});
    }
}

void Updater::queryUpdateStatusHandler(val_type_t val, const std::vector<char>& payload)
{
    (void) val;
    (void) payload;

    m_UpdateInProgCtr = 0;  // Reset the update in progress counter

    std::lock_guard<std::mutex> lock(m_StatusMutex);
    Base::DoAck(m_InstallState, m_InstallProgress);
}

void Updater::finalizeUpdateHandler(val_type_t val, const std::vector<char>& payload)
{
    (void) val;
    (void) payload;

    m_UpdateInProgCtr = UPDATE_PROG_TIMEOUT;  // Reset the update in progress counter

    mLogger->log(Logger::LOG_LVL_INFO, "Finalizing firmware installation\r\n");
    // Perform any necessary finalization steps after a successful firmware installation
    // For example, reboot the system or clean up temporary files
    if (updateFile.isOpen())
    {
        std::string filePath = updateFile.getFilePath();
        if (updateFile.remove() < 0)
        {
            mLogger->log(Logger::LOG_LVL_ERROR, "Failed to remove update file: %s\r\n", filePath.c_str());
            Base::DoAck(false, {});
            return;
        }
        mLogger->log(Logger::LOG_LVL_INFO, "Update file closed\r\n");
    }

    // Set the reset flag
    lockFile.close();
    m_DoReset.store(true);
    Base::DoAck(true, {});
}

void Updater::OnUpdateServerCleanStateHandler(val_type_t val, const std::vector<char>& payload)
{
    (void) val;
    (void) payload;
    mLogger->log(Logger::LOG_LVL_INFO, "Update server received clean state command\r\n");

    m_UpdateStopped.store(true);  // Set the update stopped flag
    m_InstallProgress = 0;  // Reset installation progress
    m_InstallState = true;  // Reset installation state

    // Perform necessary cleanup and reset the updater state
    if (updateFile.isOpen())
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Removing update file: %s\r\n", updateFile.getFilePath().c_str());
        updateFile.remove();
    }

    if (lockFile.isOpen())
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Removing lock file\r\n");
        lockFile.remove();
    }

    if (m_fwFileAdapter)
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Closing and removing firmware file adapter\r\n");
        m_fwFileAdapter.reset();
    }
    else
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Firmware file adapter is already closed\r\n");
    }
    Base::DoAck(true, {});
}

void Updater::OnFileWrite(std::vector<char>& data)
{
    if (m_UpdateStopped.load())
    {
        return;
    }

    m_UpdateInProgCtr = 0;  // Reset the update in progress counter
    mLogger->log(Logger::LOG_LVL_DEBUG, "Firmware data chunk written of size: %zu\r\n", data.size());
    std::vector<uint8_t> firmwareData(data.begin(), data.end());
    if(updateFile.write(data))
    {
        mLogger->log(Logger::LOG_LVL_DEBUG, "Firmware data chunk written successfully\r\n");
    }
    else
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to write firmware data chunk\r\n");
    }
}

int Updater::OnUpdateServerDoorBell(const nlohmann::json& j)
{
    m_UpdateInProgCtr = 0;  // Reset the update in progress counter

    try
    {
        mLogger->log(Logger::LOG_LVL_INFO, "Update server received doorbell signal of size: %zu\r\n", j.size());
        if (j.contains("status"))
        {
            std::lock_guard<std::mutex> lock(m_StatusMutex);
            if (!j["status"].get<bool>())
            {
                mLogger->log(Logger::LOG_LVL_ERROR, "Update server reported an error during firmware installation\r\n");
                m_InstallState = false;
            }
        }

        if (!m_InstallState)
        {
            mLogger->log(Logger::LOG_LVL_ERROR, "Firmware installation failed. Please check the update server logs for details.\r\n");
            return -1;
        }

        if (j.contains("percentage"))
        {
            std::lock_guard<std::mutex> lock(m_StatusMutex);
            m_InstallProgress = j["percentage"].get<int>();
            mLogger->log(Logger::LOG_LVL_DEBUG, "Update progress: %d%%\r\n", m_InstallProgress);
        }
    }
    catch (const std::exception& e)
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to process update server doorbell signal: %s\r\n", e.what());
        return -1;
    }
    return 0;
}

int Updater::OnWebAppDoorBell(const nlohmann::json& data)
{
    if (data.contains("ping"))
    {
        mLogger->log(Logger::LOG_LVL_DEBUG, "Received ping from web app\r\n");
        CommsAdapter->RefreshConnectionState();
    }
    else if (data.contains("status"))
    {
        if (data["status"].get<bool>())
        {
            mLogger->log(Logger::LOG_LVL_INFO, "Web app reported update in progress\r\n");
            m_UpdateInProgress.store(true);

            // Blocks updates coming from the host
            DoCommandWindDown();
        }
        else
        {
            mLogger->log(Logger::LOG_LVL_INFO, "Web app reported update ended\r\n");
            m_UpdateInProgress.store(false);
        }
    }

    return 0;
}

void Updater::DoCommandWindDown(void)
{
    std::lock_guard<std::mutex> lock(m_StatusMutex);
    mLogger->log(Logger::LOG_LVL_INFO, "Performing wind down operations for the updater module\r\n");
    // Stop motors
    if (motorAdapter && motorAdapter->stopCmd() < 0)
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to stop motors during wind down\r\n");
    }

    // Close camera connections
    if (CameraAdapter && CameraAdapter->stopCmd() < 0)
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to close camera connections during wind down\r\n");
    }
}

void Updater::DoCommandWindUp(void)
{
    std::lock_guard<std::mutex> lock(m_StatusMutex);
    mLogger->log(Logger::LOG_LVL_INFO, "Performing wind up operations for the updater module\r\n");
    // Start motors
    if (motorAdapter && motorAdapter->startCmd() < 0)
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to start motors during wind up\r\n");
    }

    // Re-establish camera connections
    if (CameraAdapter && CameraAdapter->startCmd() < 0)
    {
        mLogger->log(Logger::LOG_LVL_ERROR, "Failed to re-establish camera connections during wind up\r\n");
    }
}

void Updater::OnTimer()
{
    static int counter = 5;  // Counter to track the number of timer ticks
    static bool once = false;  // Flag to ensure the message is logged only once
    if (m_DoReset.load())
    {
        if (!once)
        {
            mLogger->log(Logger::LOG_LVL_INFO, "Updater timer callback: Resetting system after update\r\n");
            once = true;
        }
        // Perform system reset or reboot here
        if (counter == 0)
        {
            mLogger->log(Logger::LOG_LVL_INFO, "System reset now\r\n");
            // Perform system reset or reboot here
            std::system("reboot");
            m_DoReset.store(true);  // Reset the flag after handling
        }
        else
        {
            counter--;
        }
    }

    if (m_UpdateInProgCtr >= UPDATE_PROG_TIMEOUT)
    {
        if (lockFile.isOpen())
        {
            mLogger->log(Logger::LOG_LVL_INFO, "Update in progress timeout reached. Closing lock file.\r\n");
            lockFile.close();
        }
    }
    else
    {
        m_UpdateInProgCtr ++;
    }
}

int Updater::OnReply(Msg::MessageAck<std::vector<char>>& ack)
{
    mLogger->log(Logger::LOG_LVL_DEBUG, "Updater received reply for Command ID: %d, Seq ID: %d\r\n",
                                ack.mCommandID, ack.mSeqID);
    if (mPendingSeqId.empty())
    {
        mLogger->log(Logger::LOG_LVL_WARN, "No pending sequence IDs to match the reply\r\n");
        return -1;
    }

    auto it = m_AckMap.find(ack.mSeqID);
    if (it != m_AckMap.end())
    {
        mLogger->log(Logger::LOG_LVL_DEBUG, "Matched reply with pending command. Command ID: %d, Seq ID: %d\r\n",
                                    ack.mCommandID, ack.mSeqID);
        m_AckMap.erase(it);  // Remove the matched entry from the acknowledgment map
        ModuleDefs::DeviceType srcId = static_cast<ModuleDefs::DeviceType>(ack.mAckSrc);
        switch (srcId)
        {
            case ModuleDefs::DeviceType::MotorControllerModule:
                
                break;
            
            default:
                mLogger->log(Logger::LOG_LVL_WARN, "Unhandled device type in reply: %d\r\n", srcId);
                break;
        }
    }
    return 0;
}

void Updater::mainProc()
{
    using nlohmann::json;
    Logger* logger = Logger::getLoggerInst();
    while(m_Running.load())
    {
        std::unique_lock<std::mutex> lock(m_CondMutex);
        {
            m_StatusCv.wait(lock);
            logger->log(Logger::LOG_LVL_INFO, "Updater mainProc thread awakened\r\n");
        }

        while(m_InstallProgress < 100 && m_Running.load())
        {
            // Poll the update status buffer for new updates
            json j =
            {
                {"command",   WebAppIface::READ_UPDATE_STATUS }
            };

            m_updaterServerAdapter->dispatchUpdater(j);
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }

        logger->log(Logger::LOG_LVL_INFO, "Updater mainProc thread exiting\r\n");
    }
}
} // namespace Modules