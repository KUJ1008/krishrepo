package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.influxdb.InfluxDB;
import org.influxdb.InfluxDBFactory;
import org.influxdb.dto.Point;
import org.influxdb.dto.Query;
import org.influxdb.dto.QueryResult;

import java.util.concurrent.TimeUnit;
import java.util.Map;
import java.util.HashMap;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.Executors;
import java.util.concurrent.ExecutorService;

/**
 * DataLogger - Combined logging subsystem with static interface
 * 
 * This class provides a unified logging solution that offers:
 * - Static methods for easy subsystem access
 * - InfluxDB integration
 * - Asynchronous logging
 * - Rate limiting and queue management
 * 
 * Benefits:
 * - Simpler architecture (one class instead of two)
 * - No wrapper overhead
 * - All logging logic in one place
 * - Easier to maintain and understand
 */
public class DataLogger {

    // ==================== CONFIGURATION PARAMETERS ====================

    // InfluxDB connection settings
    private static final String INFLUXDB_URL = "http://192.168.43.108:8086";
    private static final String INFLUXDB_USERNAME = "admin";
    private static final String INFLUXDB_PASSWORD = "admin123";
    private static final String INFLUXDB_DATABASE = "ftc_robot_data";
    private static final String INFLUXDB_RETENTION_POLICY = "autogen";

    // Logging configuration
    private static final int MAX_QUEUE_SIZE = 1000;
    private static final int BATCH_SIZE = 50;
    private static final int FLUSH_INTERVAL_MS = 1000;
    private static final String SUBSYSTEM_TAG = "subsystem";

    // Common field names
    private static final String FIELD_TIMESTAMP = "timestamp";
    private static final String TAG_DATA_TYPE = "data_type";
    
    // Common query strings
    private static final String QUERY_SHOW_DATABASES = "SHOW DATABASES";

    // ==================== STATIC REFERENCES ====================

    private static InfluxDB influxDB;
    private static ElapsedTime runtime;
    private static boolean isInitialized = false;
    private static boolean isConnected = false;

    // Asynchronous logging
    private static BlockingQueue<Point> logQueue;
    private static ExecutorService executorService;
    private static boolean isLoggingEnabled = true;

    // Private constructor to prevent instantiation
    private DataLogger() {
        // Utility class - no instantiation needed
    }

    // ==================== ENUMS ====================

    /**
     * Log levels for different types of data
     */
    public enum LogLevel {
        DEBUG,    // Detailed debugging information
        INFO,     // General information
        WARNING,  // Warning conditions
        ERROR     // Error conditions
    }

    /**
     * Data types for different measurements
     */
    public enum DataType {
        TELEMETRY,     // Robot telemetry data
        PERFORMANCE,   // Performance metrics
        STATUS,        // System status
        ERROR,         // Error logs
        CUSTOM         // Custom data
    }

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the data logger
     * @return true if initialization successful, false otherwise
     */
    public static boolean init() {
        try {
            // Initialize runtime
            runtime = new ElapsedTime();
            
            // Initialize queue and executor
            logQueue = new LinkedBlockingQueue<>(MAX_QUEUE_SIZE);
            executorService = Executors.newSingleThreadExecutor();
            
            // Connect to InfluxDB with retry logic
            if (!connectToInfluxDB()) {
                return false;
            }
            
            // Verify connection is working
            if (!testConnection()) {
                isConnected = false;
                isInitialized = false;
                return false;
            }
            
            // Set connection settings
            influxDB.enableBatch(BATCH_SIZE, FLUSH_INTERVAL_MS, TimeUnit.MILLISECONDS);
            
            // Create database if it doesn't exist
            createDatabaseIfNotExists();
            
            // Start background logging thread
            startBackgroundLogging();
            
            isConnected = true;
            isInitialized = true;
            
            // Log initialization
            logInfo("DataLogger", "Initialized successfully", DataType.STATUS);
            
            return true;
            
        } catch (Exception _) {
            isConnected = false;
            isInitialized = false;
            return false;
        }
    }

    /**
     * Connect to InfluxDB with retry logic
     * @return true if connection successful, false otherwise
     */
    private static boolean connectToInfluxDB() {
        int maxRetries = 1;
        int retryDelay = 1000; // 1 second
        
        for (int attempt = 1; attempt <= maxRetries; attempt++) {
            try {
                // Attempt to connect
                influxDB = InfluxDBFactory.connect(INFLUXDB_URL, INFLUXDB_USERNAME, INFLUXDB_PASSWORD);
                
                // Test the connection with a simple query
                Query testQuery = new Query(QUERY_SHOW_DATABASES, "");
                QueryResult result = influxDB.query(testQuery);
                
                if (result != null && !result.hasError()) {
                    return true;
                }
                
            } catch (Exception _) {
                // Connection failed, try again if we have retries left
                if (attempt < maxRetries) {
                    try {
                        Thread.sleep(retryDelay);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        return false;
                    }
                }
            }
        }
        
        return false;
    }

    /**
     * Create database if it doesn't exist
     */
    private static void createDatabaseIfNotExists() {
        try {
            Query query = new Query("CREATE DATABASE " + INFLUXDB_DATABASE, INFLUXDB_DATABASE);
            influxDB.query(query);
        } catch (Exception _) {
            // Database might already exist, which is fine
        }
    }

    /**
     * Start background logging thread
     */
    private static void startBackgroundLogging() {
        executorService.submit(() -> {
            long lastHealthCheck = 0;
            long healthCheckInterval = 10000; // Check every 10 seconds
            
            while (isLoggingEnabled) {
                try {
                    long currentTime = System.currentTimeMillis();
                    
                    // Periodic health check
                    if (currentTime - lastHealthCheck > healthCheckInterval) {
                        if (!isInfluxDBHealthy()) {
                            isConnected = false;
                            // Attempt to reconnect
                            if (reconnect()) {
                                // Reconnection successful
                            }
                        }
                        lastHealthCheck = currentTime;
                    }
                    
                    // Process queued log entries only if connected
                    if (isConnected) {
                        processLogQueue();
                    }
                    
                    Thread.sleep(100); // Small delay to prevent busy waiting
                } catch (InterruptedException _) {
                    Thread.currentThread().interrupt();
                    break;
                } catch (Exception _) {
                    // Log error but continue
                }
            }
        });
    }

    /**
     * Process queued log entries
     */
    private static void processLogQueue() {
        try {
            if (!logQueue.isEmpty() && influxDB != null && isConnected) {
                // Process up to BATCH_SIZE entries at once
                int processed = 0;
                while (!logQueue.isEmpty() && processed < BATCH_SIZE) {
                    Point point = logQueue.poll();
                    if (point != null) {
                        influxDB.write(INFLUXDB_DATABASE, INFLUXDB_RETENTION_POLICY, point);
                        processed++;
                    } else {
                        break;
                    }
                }
            }
        } catch (Exception _) {
            // If write fails, mark as disconnected
            isConnected = false;
        }
    }

    // ==================== PUBLIC LOGGING METHODS ====================

    /**
     * Log telemetry data
     * @param subsystem Subsystem name
     * @param measurement Measurement name
     * @param fields Data fields
     * @param tags Data tags
     */
    public static void logTelemetry(String subsystem, String measurement, Map<String, Object> fields, Map<String, String> tags) {
        logData(subsystem, measurement, fields, tags, DataType.TELEMETRY, LogLevel.INFO);
    }

    /**
     * Log performance metrics
     * @param subsystem Subsystem name
     * @param measurement Measurement name
     * @param fields Performance data
     * @param tags Performance tags
     */
    public static void logPerformance(String subsystem, String measurement, Map<String, Object> fields, Map<String, String> tags) {
        logData(subsystem, measurement, fields, tags, DataType.PERFORMANCE, LogLevel.INFO);
    }

    /**
     * Log system status
     * @param subsystem Subsystem name
     * @param status Status message
     * @param dataType Data type
     */
    public static void logStatus(String subsystem, String status, DataType dataType) {
        Map<String, Object> fields = new HashMap<>();
        fields.put("status", status);
        fields.put(FIELD_TIMESTAMP, System.currentTimeMillis());
        
        Map<String, String> tags = new HashMap<>();
        tags.put(SUBSYSTEM_TAG, subsystem);
        tags.put(TAG_DATA_TYPE, dataType.toString());
        
        logData(subsystem, "system_status", fields, tags, dataType, LogLevel.INFO);
    }

    /**
     * Log error information
     * @param subsystem Subsystem name
     * @param errorMessage Error message
     * @param exception Exception details
     */
    public static void logError(String subsystem, String errorMessage, Exception exception) {
        Map<String, Object> fields = new HashMap<>();
        fields.put("error_message", errorMessage);
        fields.put("exception", exception != null ? exception.getMessage() : "No exception");
        fields.put(FIELD_TIMESTAMP, System.currentTimeMillis());
        
        Map<String, String> tags = new HashMap<>();
        tags.put(SUBSYSTEM_TAG, subsystem);
        tags.put(TAG_DATA_TYPE, DataType.ERROR.toString());
        
        logData(subsystem, "error_log", fields, tags, DataType.ERROR, LogLevel.ERROR);
    }

    /**
     * Log custom data
     * @param subsystem Subsystem name
     * @param measurement Measurement name
     * @param fields Custom data fields
     * @param tags Custom data tags
     * @param logLevel Log level
     */
    public static void logCustom(String subsystem, String measurement, Map<String, Object> fields, Map<String, String> tags, LogLevel logLevel) {
        logData(subsystem, measurement, fields, tags, DataType.CUSTOM, logLevel);
    }

    /**
     * Log info message
     * @param subsystem Subsystem name
     * @param message Info message
     * @param dataType Data type
     */
    public static void logInfo(String subsystem, String message, DataType dataType) {
        logStatus(subsystem, message, dataType);
    }

    /**
     * Log warning message
     * @param subsystem Subsystem name
     * @param message Warning message
     * @param dataType Data type
     */
    public static void logWarning(String subsystem, String message, DataType dataType) {
        Map<String, Object> fields = new HashMap<>();
        fields.put("warning_message", message);
        fields.put(FIELD_TIMESTAMP, System.currentTimeMillis());
        
        Map<String, String> tags = new HashMap<>();
        tags.put(SUBSYSTEM_TAG, subsystem);
        tags.put(TAG_DATA_TYPE, dataType.toString());
        
        logData(subsystem, "warning_log", fields, tags, dataType, LogLevel.WARNING);
    }

    // ==================== PRIVATE LOGGING METHODS ====================

    /**
     * Core logging method
     * @param subsystem Subsystem name
     * @param measurement Measurement name
     * @param fields Data fields
     * @param tags Data tags
     * @param dataType Data type
     * @param logLevel Log level
     */
    private static void logData(String subsystem, String measurement, Map<String, Object> fields, Map<String, String> tags, 
                        DataType dataType, LogLevel logLevel) {
        if (!isInitialized || !isConnected || !isLoggingEnabled) {
            return;
        }

        try {
            Point.Builder pointBuilder = Point.measurement(measurement)
                    .time(System.currentTimeMillis(), TimeUnit.MILLISECONDS);

            // Add fields
            if (fields != null) {
                for (Map.Entry<String, Object> entry : fields.entrySet()) {
                    pointBuilder.field(entry.getKey(), entry.getValue());
                }
            }

            // Add tags
            if (tags != null) {
                for (Map.Entry<String, String> entry : tags.entrySet()) {
                    pointBuilder.tag(entry.getKey(), entry.getValue());
                }
            }

            // Add common tags
            pointBuilder.tag("log_level", logLevel.toString())
                      .tag(TAG_DATA_TYPE, dataType.toString())
                      .tag(SUBSYSTEM_TAG, subsystem)
                      .tag("robot_time", String.valueOf(runtime.milliseconds()));

            Point point = pointBuilder.build();
            
            // Add to queue for asynchronous processing
            if (!logQueue.offer(point)) {
                // Queue is full, remove oldest entry and add new one
                logQueue.poll();
                logQueue.offer(point);
            }

        } catch (Exception _) {
            // Handle logging errors gracefully
        }
    }

    // ==================== UTILITY METHODS ====================

    /**
     * Check if logging is enabled
     * @return true if logging is enabled
     */
    public static boolean isLoggingEnabled() {
        return isLoggingEnabled;
    }

    /**
     * Enable or disable logging
     * @param enabled true to enable logging, false to disable
     */
    public static void setLoggingEnabled(boolean enabled) {
        isLoggingEnabled = enabled;
    }

    /**
     * Check if connected to InfluxDB
     * @return true if connected
     */
    public static boolean isConnected() {
        return isConnected;
    }

    /**
     * Get queue size
     * @return Current queue size
     */
    public static int getQueueSize() {
        return logQueue != null ? logQueue.size() : 0;
    }

    /**
     * Test database connection
     * @return true if connection is working
     */
    public static boolean testConnection() {
        try {
            if (influxDB != null) {
                // Test with a simple ping query
                Query query = new Query(QUERY_SHOW_DATABASES, "");
                QueryResult result = influxDB.query(query);
                
                if (result != null && !result.hasError()) {
                    // Additional test - try to query our specific database
                    Query dbQuery = new Query("SHOW MEASUREMENTS", INFLUXDB_DATABASE);
                    QueryResult dbResult = influxDB.query(dbQuery);
                    return dbResult != null && !dbResult.hasError();
                }
            }
            return false;
        } catch (Exception _) {
            return false;
        }
    }

    /**
     * Check if InfluxDB is healthy and responsive
     * @return true if InfluxDB is healthy
     */
    public static boolean isInfluxDBHealthy() {
        try {
            if (influxDB == null) {
                return false;
            }
            
            // Simple health check - try to ping InfluxDB
            Query pingQuery = new Query(QUERY_SHOW_DATABASES, "");
            QueryResult result = influxDB.query(pingQuery);
            
            return result != null && !result.hasError();
        } catch (Exception _) {
            return false;
        }
    }

    /**
     * Reconnect to InfluxDB if connection is lost
     * @return true if reconnection successful
     */
    public static boolean reconnect() {
        try {
            // Close existing connection
            if (influxDB != null) {
                influxDB.close();
            }
            
            // Attempt to reconnect
            if (connectToInfluxDB() && testConnection()) {
                isConnected = true;
                return true;
            }
            
            isConnected = false;
            return false;
        } catch (Exception _) {
            isConnected = false;
            return false;
        }
    }

    /**
     * Shutdown the data logger
     */
    public static void shutdown() {
        isLoggingEnabled = false;
        
        // Shutdown executor
        if (executorService != null) {
            executorService.shutdown();
        }
        
        // Close InfluxDB connection
        if (influxDB != null) {
            influxDB.close();
        }
        
        isConnected = false;
        isInitialized = false;
    }
}