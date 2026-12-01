#include "radar_client.c"

extern volatile uint32_t checks,failures,first_failure;
#define CHECK(id, condition) do { checks++; if (!(condition)) { failures++; if (!first_failure) first_failure=(id); } } while (0)
static uint8_t received;
static uint32_t parsed,bad;
static void on_test_path(const radar_client_path_result_t *result)
{
    received=result->status;
    parsed++;
}
static void on_test_error(const radar_client_error_t *error)
{
    if(error->kind==RADAR_CLIENT_ERROR_BAD_EVENT)bad++;
}

void competition_radar_wire_cases(void)
{
    link_message_t message={0};
    uint32_t variant;
    callbacks.path=on_test_path;
    callbacks.error=on_test_error;
    for(variant=0U;variant<6U;variant++) {
        clear_transaction();
        transaction.active=transaction.tx_started=true;
        transaction.ack_ok=variant!=1U;
        transaction.request_sequence=19U;
        transaction.requested_start=14U;
        transaction.requested_goal=10U;
        transaction.operation=RADAR_CLIENT_OPERATION_PLAN_PATH;
        message.payload_length=6U;
        message.payload[0]=variant==3U?18U:19U;
        message.payload[2]=variant==4U?7U:variant==5U?0U:RADAR_PATH_UNREACHABLE;
        message.payload[3]=14U;
        message.payload[4]=variant==2U?11U:10U;
        parsed=bad=0U;
        handle_path(&message);
        CHECK(122U,parsed==(variant==0U));
        CHECK(123U,bad==(variant==2U || variant>=4U));
        CHECK(124U,transaction.result_seen==(variant==1U));
        if(!variant) CHECK(125U,received==RADAR_PATH_UNREACHABLE && !transaction.active);
    }
}
