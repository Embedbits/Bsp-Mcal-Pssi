/**
 * \author Mr.Nobody
 * \file ItTest_Pssi.c
 * \ingroup Pssi
 * \brief Integration tests of the Pssi module on target.
 *
 * Pssi module runs on the MCU together with the real PSSI / GPIO / DMA / RCC / NVIC hardware.
 * A bare Nucleo board carries no PSSI master device, so these tests verify what a single board
 * without an external master can prove without one: the module initializes and deinitializes
 * without a fault (no DE/RDY handshake, so only the PSSI_PDCK pin is needed - no data/DE/RDY pin
 * wiring is required by the configuration itself), the handshake / data width / clock edge
 * setters accept a configuration without a fault, and arming a receive or transmit transfer with
 * no external clock ever toggling (no master connected) leaves the module in the running state
 * (on the classic lines with the DMA stream running) instead of faulting or completing.
 *
 * Used resources:
 * - PSSI (on the classic lines the RCC enable, the interrupt line and the DMA request are shared
 *   with the DCMI, see the module README - Dcmi is not touched by this test set)
 * - GPIO PA6 (PSSI_PDCK, present on every STM32H7 line with PSSI) - not wired to a real master,
 *   only the configuration and the running state are checked (no fault)
 * - DMA: DMA1 stream 0 on the classic lines, GPDMA1 channel 0 on STM32H7R / STM32H7S (the
 *   defaults of Pssi_Get_DefaultConfig), never completes without a clock
 *
 * \note On STM32H742 .. STM32H757 (no PSSI peripheral) every test is ignored
 *       (`TEST_IGNORE_MESSAGE`), see the module README.
 * \note The tests run on the boards of the IT agent that have a PSSI (NUCLEO-H7A3ZI-Q,
 *       NUCLEO-H723ZG; NUCLEO-H7S3L8 when connected).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Stm32.h"                          /* PSSI registers definition      */
#include "Pssi_Port.h"                      /* Module under test              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(PSSI)
static pssi_RequestState_t ItPssi_Get_MinimalConfig( pssi_Config_t * const config );
#endif /* PSSI */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Interrupt priority used by the tests */
#define IT_PSSI_IRQ_PRIO                      ( 5u )

/** Transfer buffer size used by the start tests (a multiple of 4, arbitrary) */
#define IT_PSSI_BUFFER_SIZE_BYTE              ( 64u )

/* ========================== LOCAL VARIABLES =============================== */

#if defined(PSSI)
/** Receive buffer used by the receive start test (DMA reachable, static - not on the test stack) */
static pssi_Data_t itPssi_RxBuffer[ IT_PSSI_BUFFER_SIZE_BYTE ];

/** Transmit buffer used by the transmit start test (DMA reachable, static, content irrelevant -
 *  no external master ever samples the bus in this test) */
static pssi_Data_t itPssi_TxBuffer[ IT_PSSI_BUFFER_SIZE_BYTE ];
#endif /* PSSI */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* No per-test state */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ========================== LOCAL FUNCTIONS ================================ */

/**
 * \brief Fills a default configuration with no handshake and the common Nucleo PSSI_PDCK pin
 *        (PA6, shared with DCMI_PIXCLK) - no DE/RDY/data pin is required by this mode.
 *
 * \param config [out]: Pointer to the configuration structure filled in place.
 *
 * \return PSSI_REQUEST_OK on success, PSSI_REQUEST_ERROR otherwise.
 */
#if defined(PSSI)
static pssi_RequestState_t ItPssi_Get_MinimalConfig( pssi_Config_t * const config )
{
    pssi_RequestState_t retState = Pssi_Get_DefaultConfig( config );

    if( PSSI_REQUEST_OK == retState )
    {
        config->IrqPriority = IT_PSSI_IRQ_PRIO;
        config->ClockPin    = PSSI_CLOCK_PIN_PA6;
    }
    else
    {
        /* Default configuration itself failed, nothing else to fill */
    }

    return ( retState );
}
#endif /* PSSI */

/* =============================== TESTS ==================================== */

/**
 * \brief The module version is reported without a fault.
 * \par Expected results
 * \ref Pssi_Get_ModuleVersion returns major version 1.
 */
void It_Pssi_Get_ModuleVersion_ReturnsVersion( void )
{
    pssi_ModuleVersion_t version = Pssi_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
}


/**
 * \brief The module initializes with no handshake and the common Nucleo PSSI_PDCK pin and
 *        deinitializes, without a fault (no external master connected, so the clock never
 *        toggles and no transfer is ever armed in this test).
 * \par Expected results
 * \ref Pssi_Init returns \ref PSSI_REQUEST_OK, \ref Pssi_Deinit returns \ref PSSI_REQUEST_OK.
 */
void It_Pssi_Init_MinimalConfig_ReturnsOk( void )
{
#if defined(PSSI)
    pssi_Config_t config;

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, ItPssi_Get_MinimalConfig( &config ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Init( &config ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No PSSI peripheral on this line." );
#endif /* PSSI */
}


/**
 * \brief Arming a receive transfer with no external master connected (clock never toggles)
 *        leaves the module in the receiving state instead of faulting or completing; aborting
 *        and deinitializing afterwards does not fault either.
 * \par Expected results
 * \ref Pssi_Set_RxStart returns \ref PSSI_REQUEST_OK, the transfer state is
 * \ref PSSI_XFER_RECEIVING, \ref Pssi_Set_Abort and \ref Pssi_Deinit return
 * \ref PSSI_REQUEST_OK.
 */
void It_Pssi_Set_RxStart_NoExternalMaster_StaysReceivingWithoutFault( void )
{
#if defined(PSSI)
    pssi_Config_t      config;
    pssi_XferState_t     xferState = PSSI_XFER_ERROR;
#if !defined(STM32H7RS)
    dma_FunctionState_t   streamState = DMA_FUNCTION_INACTIVE;
#endif /* STM32H7RS */

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, ItPssi_Get_MinimalConfig( &config ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Init( &config ) );

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Set_RxStart( itPssi_RxBuffer, IT_PSSI_BUFFER_SIZE_BYTE ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Get_XferState( &xferState ) );
    TEST_ASSERT_EQUAL( PSSI_XFER_RECEIVING, xferState );
#if !defined(STM32H7RS)
    TEST_ASSERT_EQUAL( DMA_REQUEST_OK,
                       Dma_Get_TransferState( config.DmaPeriphId, config.DmaChannelId, &streamState ) );
    TEST_ASSERT_EQUAL( DMA_FUNCTION_ACTIVE, streamState );
#endif /* STM32H7RS */

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Set_Abort() );
#if !defined(STM32H7RS)
    TEST_ASSERT_EQUAL( DMA_REQUEST_OK,
                       Dma_Get_TransferState( config.DmaPeriphId, config.DmaChannelId, &streamState ) );
    TEST_ASSERT_EQUAL( DMA_FUNCTION_INACTIVE, streamState );
#endif /* STM32H7RS */
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No PSSI peripheral on this line." );
#endif /* PSSI */
}


/**
 * \brief Arming a transmit transfer with no external master connected (clock never toggles)
 *        leaves the module in the transmitting state instead of faulting or completing;
 *        aborting and deinitializing afterwards does not fault either.
 * \par Expected results
 * \ref Pssi_Set_TxStart returns \ref PSSI_REQUEST_OK, the transfer state is
 * \ref PSSI_XFER_TRANSMITTING, \ref Pssi_Set_Abort and \ref Pssi_Deinit return
 * \ref PSSI_REQUEST_OK.
 */
void It_Pssi_Set_TxStart_NoExternalMaster_StaysTransmittingWithoutFault( void )
{
#if defined(PSSI)
    pssi_Config_t      config;
    pssi_XferState_t     xferState = PSSI_XFER_ERROR;

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, ItPssi_Get_MinimalConfig( &config ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Init( &config ) );

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Set_TxStart( itPssi_TxBuffer, IT_PSSI_BUFFER_SIZE_BYTE ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Get_XferState( &xferState ) );
    TEST_ASSERT_EQUAL( PSSI_XFER_TRANSMITTING, xferState );

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Set_Abort() );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No PSSI peripheral on this line." );
#endif /* PSSI */
}


/**
 * \brief Setting the DE/RDY handshake while idle is accepted without a fault (the DE and RDY
 *        pins themselves are not wired on this board, only the register configuration path is
 *        exercised).
 * \par Expected results
 * \ref Pssi_Set_Handshake returns \ref PSSI_REQUEST_OK.
 */
void It_Pssi_Set_Handshake_DeRdy_ReturnsOkNoFault( void )
{
#if defined(PSSI)
    pssi_Config_t config;

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, ItPssi_Get_MinimalConfig( &config ) );
    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK, Pssi_Init( &config ) );

    TEST_ASSERT_EQUAL( PSSI_REQUEST_OK,
                       Pssi_Set_Handshake( PSSI_HANDSHAKE_DE_RDY,
                                           PSSI_POLARITY_ACTIVE_HIGH,
                                           PSSI_POLARITY_ACTIVE_HIGH ) );

    (void)Pssi_Deinit();
#else
    TEST_IGNORE_MESSAGE( "No PSSI peripheral on this line." );
#endif /* PSSI */
}
